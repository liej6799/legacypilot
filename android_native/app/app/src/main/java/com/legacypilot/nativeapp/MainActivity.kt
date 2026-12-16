package com.legacypilot.nativeapp

import android.Manifest
import android.app.Activity
import android.content.pm.PackageManager
import android.content.res.AssetManager
import android.os.Build
import android.os.Bundle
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
 *  - Hands Surface + AssetManager + cacheDir ONCE to NDK C++23.
 *  - ZERO per-frame Java/Kotlin calls, ZERO Java camera handling, ZERO Java UI rendering.
 */
class MainActivity : Activity(), SurfaceHolder.Callback {

    companion object {
        private const val REQ_CAMERA = 1001

        init {
            System.loadLibrary("legacypilot_native")
        }
    }

    private var nativeHandle: Long = 0L
    private var surfaceView: SurfaceView? = null
    private var pendingSurface: Surface? = null
    private var pendingW: Int = 0
    private var pendingH: Int = 0
    private var pipelineStarted: Boolean = false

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
        if (nativeHandle != 0L) {
            nativeDestroy(nativeHandle)
            nativeHandle = 0L
        }
    }

    private fun tryStartNativePipeline() {
        val surf = pendingSurface ?: return
        if (pipelineStarted || nativeHandle == 0L) return
        if (checkSelfPermission(Manifest.permission.CAMERA) != PackageManager.PERMISSION_GRANTED) return
        pipelineStarted = true
        nativeOnSurfaceReady(nativeHandle, surf, pendingW, pendingH)
    }

    private external fun nativeCreate(assetManager: AssetManager, cacheDir: String): Long
    private external fun nativeOnSurfaceReady(handle: Long, surface: Surface, width: Int, height: Int)
    private external fun nativeOnSurfaceChanged(handle: Long, width: Int, height: Int)
    private external fun nativeOnSurfaceDestroyed(handle: Long)
    private external fun nativeOnTouch(handle: Long, action: Int, x: Float, y: Float)
    private external fun nativeDestroy(handle: Long)
}
