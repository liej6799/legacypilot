package com.legacypilot.control

import android.animation.ObjectAnimator
import android.app.Activity
import android.content.Context
import android.graphics.Color
import android.os.Build
import android.os.Bundle
import android.os.Handler
import android.os.Looper
import android.util.TypedValue
import android.view.Gravity
import android.view.View
import android.view.WindowInsets
import android.view.WindowInsetsController
import android.view.WindowManager
import android.view.animation.LinearInterpolator
import android.widget.FrameLayout
import android.widget.ImageView
import android.widget.LinearLayout
import android.widget.TextView
import okhttp3.MediaType.Companion.toMediaType
import okhttp3.OkHttpClient
import okhttp3.Request
import okhttp3.RequestBody.Companion.toRequestBody
import org.json.JSONObject
import java.util.concurrent.TimeUnit
import java.util.concurrent.atomic.AtomicBoolean

/**
 * Full-screen landscape spinner & lifecycle host for LegacyPilot Native Qt5 UI.
 *
 * - Keeps screen awake via FLAG_KEEP_SCREEN_ON for the entire UI session.
 * - Shows an openpilot-style spinner while checking/starting infinix-lxc-legacypilot,
 *   waiting for manager_bridge.py, starting legacypilot, and launching Qt5 _ui + sf_presenter.
 * - Once sf_presenter renders the first Qt5 frame, hides the spinner (0% Android CPU).
 * - Automatically resumes sf_presenter when the user closes the Android notification shade
 *   (onWindowFocusChanged(true)) or returns to the app (onResume), and hides it on onPause.
 * - When the user taps EXIT UI inside Qt5 Sidebar, shows "Stopping container..." until
 *   infinix-lxc-legacypilot stops, then finishes back to Android Home (releasing keep-screen-on).
 */
class NativeUiLauncherActivity : Activity() {

    private val hostdUrl = "http://127.0.0.1:8766"
    private lateinit var bridgeUrl: String
    private var benchModePref: Boolean = true
    private var gpuOppPref: Int = 15

    private val mainHandler = Handler(Looper.getMainLooper())
    private val destroyed = AtomicBoolean(false)
    private val uiHandedOff = AtomicBoolean(false)
    private val isExiting = AtomicBoolean(false)
    private var activityResumed = false

    private lateinit var rootView: FrameLayout
    private lateinit var spinnerBox: LinearLayout
    private lateinit var trackView: ImageView
    private var trackAnimator: ObjectAnimator? = null
    private lateinit var statusText: TextView
    private lateinit var pausedHintText: TextView

    private val httpClient = OkHttpClient.Builder()
        .connectTimeout(2, TimeUnit.SECONDS)
        .readTimeout(6, TimeUnit.SECONDS)
        .build()

    private val jsonMediaType = "application/json; charset=utf-8".toMediaType()

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)

        // Never sleep while LegacyPilot UI is running
        window.addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON)

        val prefs = getSharedPreferences("legacypilot_control", Context.MODE_PRIVATE)
        bridgeUrl = (prefs.getString("bridge_url", getString(R.string.default_bridge_url))
            ?: getString(R.string.default_bridge_url)).trim().trimEnd('/')
        benchModePref = prefs.getBoolean("bench_mode", true)
        gpuOppPref = prefs.getInt("gpu_opp", 15)

        buildSpinnerUi()
        setContentView(rootView)
        applyImmersiveFullscreen()

        Thread({ runStartupAndWatchLoop() }, "lp-ui-lifecycle").start()
    }

    private fun applyImmersiveFullscreen() {
        try {
            if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.R) {
                window.setDecorFitsSystemWindows(false)
                window.insetsController?.let { controller ->
                    controller.hide(WindowInsets.Type.statusBars() or WindowInsets.Type.navigationBars())
                    controller.systemBarsBehavior =
                        WindowInsetsController.BEHAVIOR_SHOW_TRANSIENT_BARS_BY_SWIPE
                }
            } else {
                @Suppress("DEPRECATION")
                window.decorView.systemUiVisibility = (
                    View.SYSTEM_UI_FLAG_FULLSCREEN
                        or View.SYSTEM_UI_FLAG_HIDE_NAVIGATION
                        or View.SYSTEM_UI_FLAG_IMMERSIVE_STICKY
                )
            }
        } catch (_: Exception) {
        }
    }

    private fun dp(value: Int): Int =
        TypedValue.applyDimension(
            TypedValue.COMPLEX_UNIT_DIP,
            value.toFloat(),
            resources.displayMetrics,
        ).toInt()

    private fun buildSpinnerUi() {
        rootView = FrameLayout(this).apply {
            setBackgroundColor(Color.BLACK)
            setOnClickListener {
                // If user hid overlay (e.g. Volume-Down or closed shade), tapping resumes UI immediately
                if (uiHandedOff.get() && !isExiting.get()) {
                    sendHostPostAsync("/show")
                }
            }
        }

        spinnerBox = LinearLayout(this).apply {
            orientation = LinearLayout.VERTICAL
            gravity = Gravity.CENTER
            rotation = 90f
        }

        // Stock openpilot comma + rotating track spinner (exact match to selfdrive/ui/qt/spinner.cc)
        val spinnerSize = dp(136)
        val spinnerFrame = FrameLayout(this)

        val commaView = ImageView(this).apply {
            setImageResource(R.drawable.img_spinner_comma)
            scaleType = ImageView.ScaleType.FIT_CENTER
        }
        trackView = ImageView(this).apply {
            setImageResource(R.drawable.img_spinner_track)
            scaleType = ImageView.ScaleType.FIT_CENTER
        }
        spinnerFrame.addView(commaView, FrameLayout.LayoutParams(spinnerSize, spinnerSize, Gravity.CENTER))
        spinnerFrame.addView(trackView, FrameLayout.LayoutParams(spinnerSize, spinnerSize, Gravity.CENTER))

        trackAnimator = ObjectAnimator.ofFloat(trackView, View.ROTATION, 0f, 360f).apply {
            duration = 1000L
            repeatCount = ObjectAnimator.INFINITE
            interpolator = LinearInterpolator()
            start()
        }

        statusText = TextView(this).apply {
            text = "Checking LXC container..."
            setTextColor(Color.WHITE)
            setTextSize(TypedValue.COMPLEX_UNIT_SP, 20f)
            gravity = Gravity.CENTER
        }

        pausedHintText = TextView(this).apply {
            text = "LegacyPilot UI paused — tap anywhere to resume"
            setTextColor(Color.parseColor("#8892A0"))
            setTextSize(TypedValue.COMPLEX_UNIT_SP, 16f)
            gravity = Gravity.CENTER
            rotation = 90f
            visibility = View.GONE
        }

        spinnerBox.addView(spinnerFrame, LinearLayout.LayoutParams(spinnerSize, spinnerSize).apply {
            bottomMargin = dp(28)
        })

        spinnerBox.addView(statusText, LinearLayout.LayoutParams(
            LinearLayout.LayoutParams.WRAP_CONTENT,
            LinearLayout.LayoutParams.WRAP_CONTENT,
        ))

        rootView.addView(spinnerBox, FrameLayout.LayoutParams(
            FrameLayout.LayoutParams.WRAP_CONTENT,
            FrameLayout.LayoutParams.WRAP_CONTENT,
            Gravity.CENTER,
        ))

        rootView.addView(pausedHintText, FrameLayout.LayoutParams(
            FrameLayout.LayoutParams.WRAP_CONTENT,
            FrameLayout.LayoutParams.WRAP_CONTENT,
            Gravity.CENTER,
        ))
    }

    private fun setSpinnerState(message: String, showSpinner: Boolean, showPausedHint: Boolean = false) {
        mainHandler.post {
            if (destroyed.get()) return@post
            statusText.text = message
            spinnerBox.visibility = if (showSpinner) View.VISIBLE else View.GONE
            if (showSpinner) {
                if (trackAnimator?.isStarted != true) trackAnimator?.start()
                else trackAnimator?.resume()
            } else {
                trackAnimator?.pause()
            }
            pausedHintText.visibility = if (showPausedHint) View.VISIBLE else View.GONE
        }
    }

    override fun onResume() {
        super.onResume()
        activityResumed = true
        applyImmersiveFullscreen()
        if (uiHandedOff.get() && !isExiting.get()) {
            sendHostPostAsync("/show")
        }
    }

    override fun onPause() {
        super.onPause()
        activityResumed = false
        if (uiHandedOff.get() && !isExiting.get()) {
            sendHostPostAsync("/hide")
        }
    }

    override fun onWindowFocusChanged(hasFocus: Boolean) {
        super.onWindowFocusChanged(hasFocus)
        if (hasFocus) {
            applyImmersiveFullscreen()
            // User just dismissed Android notification shade -> pop right back into live Qt5 UI
            if (activityResumed && uiHandedOff.get() && !isExiting.get()) {
                sendHostPostAsync("/show")
            }
        }
    }

    override fun onDestroy() {
        destroyed.set(true)
        trackAnimator?.cancel()
        super.onDestroy()
    }

    private fun httpGetJson(url: String): JSONObject? {
        return try {
            val req = Request.Builder().url(url).get().build()
            httpClient.newCall(req).execute().use { resp ->
                if (!resp.isSuccessful) return null
                val body = resp.body?.string() ?: return null
                JSONObject(body)
            }
        } catch (_: Exception) {
            null
        }
    }

    private fun httpPostJson(url: String, jsonBody: String = "{}"): JSONObject? {
        return try {
            val req = Request.Builder()
                .url(url)
                .post(jsonBody.toRequestBody(jsonMediaType))
                .build()
            httpClient.newCall(req).execute().use { resp ->
                val body = resp.body?.string() ?: "{}"
                JSONObject(body)
            }
        } catch (_: Exception) {
            null
        }
    }

    private fun sendHostPostAsync(path: String) {
        Thread { httpPostJson("$hostdUrl$path") }.start()
    }

    private fun runStartupAndWatchLoop() {
        // 1) Check host daemon & LXC container
        setSpinnerState("Checking LXC container...", showSpinner = true)
        var st = httpGetJson("$hostdUrl/status")
        if (st == null) {
            setSpinnerState("Host daemon offline (lp_hostd)", showSpinner = true)
            sleepMs(2500)
            finishCleanly()
            return
        }

        if (!st.optBoolean("containerRunning", false)) {
            setSpinnerState("Starting LXC container...", showSpinner = true)
            httpPostJson("$hostdUrl/start_container")
            val deadline = System.currentTimeMillis() + 45_000L
            while (!destroyed.get() && System.currentTimeMillis() < deadline) {
                sleepMs(600)
                st = httpGetJson("$hostdUrl/status")
                if (st != null && st.optBoolean("containerRunning", false)) break
            }
            if (st == null || !st.optBoolean("containerRunning", false)) {
                setSpinnerState("Failed to start LXC container", showSpinner = true)
                sleepMs(2500)
                finishCleanly()
                return
            }
        }

        // 2) Wait for manager_bridge.py inside container
        if (!st.optBoolean("bridgeReady", false)) {
            setSpinnerState("Waiting for legacypilot bridge...", showSpinner = true)
            val deadline = System.currentTimeMillis() + 30_000L
            while (!destroyed.get() && System.currentTimeMillis() < deadline) {
                sleepMs(500)
                st = httpGetJson("$hostdUrl/status")
                if (st != null && st.optBoolean("bridgeReady", false)) break
            }
        }

        // 3) Start legacypilot manager automatically if not already running (for direct onroad/offroad)
        val bridgeStatus = httpGetJson("$bridgeUrl/api/status")
        if (bridgeStatus == null || !bridgeStatus.optBoolean("openpilotRunning", false)) {
            setSpinnerState("Starting legacypilot...", showSpinner = true)
            val startPayload = JSONObject().apply {
                put("benchMode", benchModePref)
                put("gpuOpp", gpuOppPref)
            }.toString()
            httpPostJson("$bridgeUrl/api/start", startPayload)
        }

        // 4) Launch real Qt5 _ui + sf_presenter (or resume if already running)
        setSpinnerState("Launching LegacyPilot UI...", showSpinner = true)
        httpPostJson("$hostdUrl/start_ui")

        // 5) Wait for sf_presenter to render the first real Qt5 frame
        val uiDeadline = System.currentTimeMillis() + 20_000L
        while (!destroyed.get() && System.currentTimeMillis() < uiDeadline) {
            sleepMs(250)
            st = httpGetJson("$hostdUrl/status")
            if (st != null && st.optBoolean("uiReady", false) && st.optBoolean("uiVisible", false)) {
                break
            }
        }

        // Hand off to SurfaceFlinger overlay: stop Android spinner animation (0% Android CPU)
        uiHandedOff.set(true)
        setSpinnerState("", showSpinner = false, showPausedHint = true)

        // 6) Lightweight session watcher: wait for EXIT UI inside Qt5 Sidebar -> stops container & closes app
        var missingUiCount = 0
        while (!destroyed.get()) {
            sleepMs(1000)
            val cur = httpGetJson("$hostdUrl/status") ?: continue
            val exiting = cur.optBoolean("exiting", false)
            val uiRunning = cur.optBoolean("uiRunning", false)
            val containerRunning = cur.optBoolean("containerRunning", false)

            if (exiting || !containerRunning) {
                isExiting.set(true)
                setSpinnerState("Stopping LXC container...", showSpinner = true, showPausedHint = false)
                // Wait until container finishes stopping cleanly
                val stopDeadline = System.currentTimeMillis() + 15_000L
                while (!destroyed.get() && System.currentTimeMillis() < stopDeadline) {
                    val s2 = httpGetJson("$hostdUrl/status")
                    if (s2 != null && !s2.optBoolean("containerRunning", false) && !s2.optBoolean("exiting", false)) {
                        break
                    }
                    sleepMs(500)
                }
                finishCleanly()
                return
            }

            if (!uiRunning) {
                missingUiCount++
                if (missingUiCount >= 3) {
                    finishCleanly()
                    return
                }
            } else {
                missingUiCount = 0
            }
        }
    }

    private fun finishCleanly() {
        mainHandler.post {
            if (!isFinishing && !isDestroyed) {
                finishAndRemoveTask()
            }
        }
    }

    private fun sleepMs(ms: Long) {
        try {
            Thread.sleep(ms)
        } catch (_: InterruptedException) {
        }
    }
}
