package com.legacypilot.nativeapp

import android.Manifest
import android.app.Activity
import android.app.PendingIntent
import android.content.BroadcastReceiver
import android.content.Context
import android.content.Intent
import android.content.IntentFilter
import android.content.pm.PackageManager
import android.content.res.AssetManager
import android.hardware.usb.UsbDevice
import android.hardware.usb.UsbDeviceConnection
import android.hardware.usb.UsbInterface
import android.hardware.usb.UsbManager
import android.location.Location
import android.location.LocationListener
import android.location.LocationManager
import android.os.Build
import android.os.Bundle
import android.util.Log
import android.view.MotionEvent
import android.view.Surface
import android.view.SurfaceHolder
import android.view.SurfaceView
import android.view.WindowInsets
import android.view.WindowInsetsController
import android.view.WindowManager
import java.io.File

/**
 * Minimal Android shell:
 *  - Requests CAMERA permission ONCE if not already granted.
 *  - Requests USB host permission for comma.ai Panda (VID 0xbbaa) ONCE and hands
 *    the raw usbdevfs file descriptor ONCE to NDK C++23 (zero Java USB I/O!).
 *  - Hands Surface + AssetManager + cacheDir ONCE to NDK C++23.
 *  - ZERO per-frame Java/Kotlin calls, ZERO Java camera/USB/UI processing.
 */
class MainActivity : Activity(), SurfaceHolder.Callback {

    companion object {
        private const val TAG = "LP_MAIN"
        private const val REQ_CAMERA = 1001
        private const val ACTION_USB_PERMISSION = "com.legacypilot.nativeapp.USB_PERMISSION"
        private const val PANDA_VID = 0xbbaa
        private const val PANDA_PID_APP = 0xddcc
        private const val PANDA_PID_BOOTSTUB = 0xddee

        init {
            System.loadLibrary("legacypilot_native")
        }
    }

    private var nativeHandle: Long = 0L
    private val uploadLifecycle = Any()
    private var routeUploader: RouteUploader? = null
    private var surfaceView: SurfaceView? = null
    private var pendingSurface: Surface? = null
    private var pendingW: Int = 0
    private var pendingH: Int = 0
    private var pipelineStarted: Boolean = false

    // One-time USB connection holder (kept alive so kernel usbdevfs FD stays valid in C++)
    private var usbManager: UsbManager? = null
    private var pandaConnection: UsbDeviceConnection? = null
    private var pandaInterface: UsbInterface? = null
    private var pandaDeviceName: String? = null
    private var usbReceiverRegistered: Boolean = false
    private var locationManager: LocationManager? = null
    private val gpsListener = LocationListener { loc: Location ->
        if (nativeHandle != 0L) {
            val spd = loc.speed.toDouble()
            val brgRad = Math.toRadians(loc.bearing.toDouble())
            val vn = spd * Math.cos(brgRad)
            val ve = spd * Math.sin(brgRad)
            val vAcc = if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.O && loc.hasVerticalAccuracy())
                loc.verticalAccuracyMeters.toDouble() else 5.0
            val sAcc = if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.O && loc.hasSpeedAccuracy())
                loc.speedAccuracyMetersPerSecond.toDouble() else 1.0
            val bAcc = if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.O && loc.hasBearingAccuracy())
                loc.bearingAccuracyDegrees.toDouble() else 10.0
            nativeOnGpsLocation(
                nativeHandle, loc.latitude, loc.longitude, loc.altitude,
                vn, ve, 0.0, loc.bearing.toDouble(),
                loc.accuracy.toDouble(), vAcc, sAcc, bAcc, 1, loc.time
            )
        }
    }

    private val usbReceiver = object : BroadcastReceiver() {
        override fun onReceive(context: Context, intent: Intent) {
            val dev: UsbDevice? = if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.TIRAMISU) {
                intent.getParcelableExtra(UsbManager.EXTRA_DEVICE, UsbDevice::class.java)
            } else {
                @Suppress("DEPRECATION")
                intent.getParcelableExtra(UsbManager.EXTRA_DEVICE)
            }
            when (intent.action) {
                ACTION_USB_PERMISSION -> {
                    val granted = intent.getBooleanExtra(UsbManager.EXTRA_PERMISSION_GRANTED, false)
                    Log.i(TAG, "USB permission result granted=$granted dev=${dev?.deviceName}")
                    if (granted && dev != null && isPanda(dev)) {
                        openPandaUsb(dev)
                    }
                }
                UsbManager.ACTION_USB_DEVICE_ATTACHED -> {
                    if (dev != null && isPanda(dev)) {
                        Log.i(TAG, "Panda USB attached: ${dev.deviceName}")
                        requestOrOpenPanda(dev)
                    }
                }
                UsbManager.ACTION_USB_DEVICE_DETACHED -> {
                    if (dev != null && dev.deviceName == pandaDeviceName) {
                        Log.i(TAG, "Panda USB detached: ${dev.deviceName}")
                        closePandaUsb()
        try { locationManager?.removeUpdates(gpsListener) } catch (_: Throwable) {}
        locationManager = null
                    }
                }
            }
        }
    }

    private fun isPanda(dev: UsbDevice): Boolean {
        return dev.vendorId == PANDA_VID &&
            (dev.productId == PANDA_PID_APP || dev.productId == PANDA_PID_BOOTSTUB)
    }

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        window.addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON)
        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.P) {
            window.attributes.layoutInDisplayCutoutMode =
                WindowManager.LayoutParams.LAYOUT_IN_DISPLAY_CUTOUT_MODE_SHORT_EDGES
        }

        val clCacheDir = File(filesDir, "cl_cache").apply { mkdirs() }.absolutePath
        nativeHandle = nativeCreate(assets, clCacheDir)

        val sv = SurfaceView(this)
        sv.holder.addCallback(this)
        sv.setOnTouchListener { _, event ->
            val act = event.actionMasked
            if (nativeHandle != 0L &&
                (act == MotionEvent.ACTION_DOWN ||
                 act == MotionEvent.ACTION_UP ||
                 act == MotionEvent.ACTION_CANCEL)
            ) {
                nativeOnTouch(nativeHandle, act, event.x, event.y)
            }
            true
        }
        surfaceView = sv
        setContentView(sv)

        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.R) {
            window.insetsController?.let {
                it.hide(WindowInsets.Type.statusBars() or WindowInsets.Type.navigationBars())
                it.systemBarsBehavior =
                    WindowInsetsController.BEHAVIOR_SHOW_TRANSIENT_BARS_BY_SWIPE
            }
        }

        if (checkSelfPermission(Manifest.permission.CAMERA) != PackageManager.PERMISSION_GRANTED) {
            requestPermissions(arrayOf(Manifest.permission.CAMERA), REQ_CAMERA)
        }

        setupPandaUsbHost()
        setupOptionalGpsHost()
        routeUploader = RouteUploader(this) {
            synchronized(uploadLifecycle) {
                nativeHandle != 0L && nativeRoutesUploadAllowed(nativeHandle)
            }
        }
    }

    private fun setupOptionalGpsHost() {
        if (checkSelfPermission(Manifest.permission.ACCESS_FINE_LOCATION) != PackageManager.PERMISSION_GRANTED) return
        try {
            val lm = getSystemService(Context.LOCATION_SERVICE) as? LocationManager ?: return
            if (lm.isProviderEnabled(LocationManager.GPS_PROVIDER)) {
                lm.requestLocationUpdates(LocationManager.GPS_PROVIDER, 1000L, 0f, gpsListener)
                locationManager = lm
            }
        } catch (_: Throwable) {
        }
    }

    private fun setupPandaUsbHost() {
        val mgr = getSystemService(Context.USB_SERVICE) as? UsbManager ?: return
        usbManager = mgr

        val filter = IntentFilter().apply {
            addAction(ACTION_USB_PERMISSION)
            addAction(UsbManager.ACTION_USB_DEVICE_ATTACHED)
            addAction(UsbManager.ACTION_USB_DEVICE_DETACHED)
        }
        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.TIRAMISU) {
            registerReceiver(usbReceiver, filter, Context.RECEIVER_EXPORTED)
        } else {
            @Suppress("UnspecifiedRegisterReceiverFlag")
            registerReceiver(usbReceiver, filter)
        }
        usbReceiverRegistered = true

        // Scan already-connected USB devices once for comma.ai Panda
        for (dev in mgr.deviceList.values) {
            if (isPanda(dev)) {
                Log.i(TAG, "Found comma Panda: ${dev.deviceName} vid=0x${dev.vendorId.toString(16)} pid=0x${dev.productId.toString(16)}")
                requestOrOpenPanda(dev)
                break
            }
        }
    }

    private fun requestOrOpenPanda(dev: UsbDevice) {
        val mgr = usbManager ?: return
        if (mgr.hasPermission(dev)) {
            openPandaUsb(dev)
        } else {
            val permIntent = Intent(ACTION_USB_PERMISSION).setPackage(packageName)
            val flags = if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.S) {
                PendingIntent.FLAG_MUTABLE or PendingIntent.FLAG_UPDATE_CURRENT
            } else {
                PendingIntent.FLAG_UPDATE_CURRENT
            }
            val pi = PendingIntent.getBroadcast(this, 0, permIntent, flags)
            Log.i(TAG, "Requesting one-time USB permission for Panda ${dev.deviceName}")
            mgr.requestPermission(dev, pi)
        }
    }

    private fun openPandaUsb(dev: UsbDevice) {
        val mgr = usbManager ?: return
        if (pandaDeviceName == dev.deviceName && pandaConnection != null) return
        closePandaUsb()
        try { locationManager?.removeUpdates(gpsListener) } catch (_: Throwable) {}
        locationManager = null

        val conn = mgr.openDevice(dev)
        if (conn == null) {
            Log.e(TAG, "UsbManager.openDevice returned null for ${dev.deviceName}")
            return
        }
        var iface: UsbInterface? = null
        if (dev.interfaceCount > 0) {
            iface = dev.getInterface(0)
            val claimed = conn.claimInterface(iface, true)
            Log.i(TAG, "Claimed Panda interface 0: $claimed")
        }
        val fd = conn.fileDescriptor
        val serial = try { dev.serialNumber ?: conn.serial ?: "" } catch (_: SecurityException) { "" }
        pandaConnection = conn
        pandaInterface = iface
        pandaDeviceName = dev.deviceName

        if (nativeHandle != 0L && fd >= 0) {
            Log.i(TAG, "Handing Panda USB fd=$fd serial=$serial to NDK C++23 pandad")
            nativeOnPandaUsbAttached(nativeHandle, fd, serial, dev.vendorId, dev.productId)
        }
    }

    private fun closePandaUsb() {
        if (nativeHandle != 0L && pandaConnection != null) {
            nativeOnPandaUsbDetached(nativeHandle)
        }
        try {
            pandaInterface?.let { pandaConnection?.releaseInterface(it) }
            pandaConnection?.close()
        } catch (_: Throwable) {
        }
        pandaInterface = null
        pandaConnection = null
        pandaDeviceName = null
    }

    override fun onRequestPermissionsResult(
        requestCode: Int,
        permissions: Array<out String>,
        grantResults: IntArray
    ) {
        super.onRequestPermissionsResult(requestCode, permissions, grantResults)
        if (requestCode == REQ_CAMERA &&
            grantResults.isNotEmpty() &&
            grantResults[0] == PackageManager.PERMISSION_GRANTED
        ) {
            tryStartNativePipeline()
        }
    }

    override fun surfaceCreated(holder: SurfaceHolder) {
        val frame = holder.surfaceFrame
        pendingSurface = holder.surface
        pendingW = frame.width()
        pendingH = frame.height()
        tryStartNativePipeline()
    }

    override fun surfaceChanged(holder: SurfaceHolder, format: Int, width: Int, height: Int) {
        pendingSurface = holder.surface
        pendingW = width
        pendingH = height
        if (pipelineStarted && nativeHandle != 0L) {
            nativeSetDisplayRotation(nativeHandle, (display?.rotation ?: Surface.ROTATION_90) * 90)
            nativeOnSurfaceChanged(nativeHandle, width, height)
        } else {
            tryStartNativePipeline()
        }
    }

    override fun surfaceDestroyed(holder: SurfaceHolder) {
        pendingSurface = null
        pipelineStarted = false
        if (nativeHandle != 0L) {
            nativeOnSurfaceDestroyed(nativeHandle)
        }
    }

    override fun onDestroy() {
        super.onDestroy()
        pipelineStarted = false
        if (usbReceiverRegistered) {
            try { unregisterReceiver(usbReceiver) } catch (_: Throwable) {}
            usbReceiverRegistered = false
        }
        closePandaUsb()
        try { locationManager?.removeUpdates(gpsListener) } catch (_: Throwable) {}
        locationManager = null
        routeUploader?.close()
        synchronized(uploadLifecycle) {
            if (nativeHandle != 0L) {
                nativeDestroy(nativeHandle)
                nativeHandle = 0L
            }
        }
    }

    private fun tryStartNativePipeline() {
        val surf = pendingSurface ?: return
        if (pipelineStarted || nativeHandle == 0L) return
        if (checkSelfPermission(Manifest.permission.CAMERA) != PackageManager.PERMISSION_GRANTED) return
        pipelineStarted = true
        nativeSetDisplayRotation(nativeHandle, (display?.rotation ?: Surface.ROTATION_90) * 90)
        nativeOnSurfaceReady(nativeHandle, surf, pendingW, pendingH)
    }

    private external fun nativeCreate(assetManager: AssetManager, cacheDir: String): Long
    private external fun nativeOnSurfaceReady(handle: Long, surface: Surface, width: Int, height: Int)
    private external fun nativeOnSurfaceChanged(handle: Long, width: Int, height: Int)
    private external fun nativeOnSurfaceDestroyed(handle: Long)
    private external fun nativeOnTouch(handle: Long, action: Int, x: Float, y: Float)
    private external fun nativeOnPandaUsbAttached(handle: Long, fd: Int, serial: String, vid: Int, pid: Int)
    private external fun nativeOnPandaUsbDetached(handle: Long)
    private external fun nativeOnGpsLocation(
        handle: Long, lat: Double, lon: Double, alt: Double,
        vn: Double, ve: Double, vd: Double, bearingDeg: Double,
        acc: Double, vAcc: Double, spdAcc: Double, brgAcc: Double,
        flags: Int, unixTsMs: Long
    )
    private external fun nativeSetDisplayRotation(handle: Long, degrees: Int)
    private external fun nativeRoutesUploadAllowed(handle: Long): Boolean
    private external fun nativeDestroy(handle: Long)
}
