package com.legacypilot.control

import android.app.Activity
import android.content.Context
import android.os.Bundle
import android.os.Handler
import android.os.Looper
import android.widget.Toast
import okhttp3.MediaType.Companion.toMediaType
import okhttp3.OkHttpClient
import okhttp3.Request
import okhttp3.RequestBody.Companion.toRequestBody
import java.util.concurrent.TimeUnit

/**
 * Zero-UI transparent home-screen shortcut launcher.
 * Tapping the "LegacyPilot UI" icon triggers the native Linux container
 * SurfaceFlinger + Mali-G610 display via manager_bridge.py and immediately
 * finishes without keeping any Android Activity open.
 */
class NativeUiLauncherActivity : Activity() {

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)

        val prefs = getSharedPreferences("legacypilot_control", Context.MODE_PRIVATE)
        val baseUrl = (prefs.getString("bridge_url", getString(R.string.default_bridge_url))
            ?: getString(R.string.default_bridge_url)).trim().trimEnd('/')

        val appCtx = applicationContext
        val mainHandler = Handler(Looper.getMainLooper())

        Thread {
            val client = OkHttpClient.Builder()
                .connectTimeout(3, TimeUnit.SECONDS)
                .readTimeout(6, TimeUnit.SECONDS)
                .build()
            val req = Request.Builder()
                .url("$baseUrl/api/native_ui/start")
                .post("{}".toRequestBody("application/json; charset=utf-8".toMediaType()))
                .build()
            try {
                client.newCall(req).execute().use { resp ->
                    if (!resp.isSuccessful) {
                        mainHandler.post {
                            Toast.makeText(
                                appCtx,
                                "LegacyPilot UI failed (HTTP ${resp.code})",
                                Toast.LENGTH_SHORT,
                            ).show()
                        }
                    }
                }
            } catch (_: Exception) {
                mainHandler.post {
                    Toast.makeText(
                        appCtx,
                        "Container offline — start infinix-lxc-legacypilot first",
                        Toast.LENGTH_SHORT,
                    ).show()
                }
            }
        }.start()

        finish()
        overridePendingTransition(0, 0)
    }
}
