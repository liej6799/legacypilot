package com.legacypilot.control

import android.os.Handler
import android.os.Looper
import okhttp3.MediaType.Companion.toMediaType
import okhttp3.OkHttpClient
import okhttp3.Request
import okhttp3.RequestBody.Companion.toRequestBody
import okhttp3.Response
import okhttp3.sse.EventSource
import okhttp3.sse.EventSourceListener
import okhttp3.sse.EventSources
import org.json.JSONObject
import java.util.concurrent.TimeUnit

class BridgeClient {
    enum class ConnectionState {
        CONNECTING,
        LIVE,
        OFFLINE,
    }

    private val sseClient = OkHttpClient.Builder()
        .connectTimeout(4, TimeUnit.SECONDS)
        .readTimeout(0, TimeUnit.MILLISECONDS)
        .retryOnConnectionFailure(true)
        .build()

    private val actionClient = OkHttpClient.Builder()
        .connectTimeout(4, TimeUnit.SECONDS)
        .readTimeout(20, TimeUnit.SECONDS)
        .writeTimeout(10, TimeUnit.SECONDS)
        .build()

    private val mainHandler = Handler(Looper.getMainLooper())
    private val jsonMediaType = "application/json; charset=utf-8".toMediaType()

    private var eventSource: EventSource? = null
    private var baseUrl: String = "http://172.28.230.205:8765"
    private var active: Boolean = false
    private var reconnectRunnable: Runnable? = null

    private var onStateChanged: ((ConnectionState, String?) -> Unit)? = null
    private var onSnapshot: ((BridgeSnapshot) -> Unit)? = null

    fun startStream(
        url: String,
        onConnection: (ConnectionState, String?) -> Unit,
        onData: (BridgeSnapshot) -> Unit,
    ) {
        stopStream()
        baseUrl = url.trim().trimEnd('/')
        onStateChanged = onConnection
        onSnapshot = onData
        active = true
        connectSse()
    }

    fun stopStream() {
        active = false
        reconnectRunnable?.let { mainHandler.removeCallbacks(it) }
        reconnectRunnable = null
        eventSource?.cancel()
        eventSource = null
    }

    private fun connectSse() {
        if (!active) return
        mainHandler.post { onStateChanged?.invoke(ConnectionState.CONNECTING, null) }

        val request = Request.Builder()
            .url("$baseUrl/api/stream")
            .header("Accept", "text/event-stream")
            .build()

        val factory = EventSources.createFactory(sseClient)
        eventSource = factory.newEventSource(request, object : EventSourceListener() {
            override fun onOpen(eventSource: EventSource, response: Response) {
                if (!active) return
                mainHandler.post { onStateChanged?.invoke(ConnectionState.LIVE, null) }
            }

            override fun onEvent(
                eventSource: EventSource,
                id: String?,
                type: String?,
                data: String,
            ) {
                if (!active) return
                try {
                    val snapshot = BridgeSnapshot.fromJson(data)
                    mainHandler.post {
                        onStateChanged?.invoke(ConnectionState.LIVE, null)
                        onSnapshot?.invoke(snapshot)
                    }
                } catch (_: Exception) {
                }
            }

            override fun onClosed(eventSource: EventSource) {
                scheduleReconnect("Stream closed")
            }

            override fun onFailure(eventSource: EventSource, t: Throwable?, response: Response?) {
                val msg = t?.localizedMessage ?: response?.message ?: "Connection failed"
                scheduleReconnect(msg)
            }
        })
    }

    private fun scheduleReconnect(reason: String) {
        if (!active) return
        eventSource?.cancel()
        eventSource = null
        mainHandler.post { onStateChanged?.invoke(ConnectionState.OFFLINE, reason) }
        val r = Runnable {
            if (active) connectSse()
        }
        reconnectRunnable = r
        mainHandler.postDelayed(r, 1500)
    }

    fun fetchLogs(offset: Long? = null, limit: Int = LogAdapter.MAX_LINES): Result<LogResponse> {
        val safeLimit = limit.coerceIn(1, LogAdapter.MAX_LINES)
        val url = if (offset != null && offset >= 0L) {
            "$baseUrl/api/logs?offset=$offset&limit=$safeLimit"
        } else {
            "$baseUrl/api/logs?limit=$safeLimit"
        }
        return try {
            val req = Request.Builder()
                .url(url)
                .get()
                .build()
            actionClient.newCall(req).execute().use { resp ->
                val body = resp.body?.string().orEmpty()
                if (resp.isSuccessful) {
                    Result.success(LogResponse.fromJson(body))
                } else {
                    Result.failure(IllegalStateException("HTTP ${resp.code}: $body"))
                }
            }
        } catch (e: Exception) {
            Result.failure(e)
        }
    }

    fun sendControlAction(
        endpoint: String,
        payload: JSONObject = JSONObject(),
    ): Result<String> {
        return try {
            val req = Request.Builder()
                .url("$baseUrl$endpoint")
                .post(payload.toString().toRequestBody(jsonMediaType))
                .build()
            actionClient.newCall(req).execute().use { resp ->
                val body = resp.body?.string().orEmpty()
                if (resp.isSuccessful) {
                    Result.success(body)
                } else {
                    Result.failure(IllegalStateException("HTTP ${resp.code}: $body"))
                }
            }
        } catch (e: Exception) {
            Result.failure(e)
        }
    }
}
