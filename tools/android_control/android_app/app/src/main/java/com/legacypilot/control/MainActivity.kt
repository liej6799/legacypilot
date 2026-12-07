package com.legacypilot.control

import android.content.Context
import android.content.res.ColorStateList
import android.os.Bundle
import android.os.SystemClock
import android.view.MotionEvent
import android.view.View
import android.widget.EditText
import android.widget.Toast
import androidx.appcompat.app.AlertDialog
import androidx.appcompat.app.AppCompatActivity
import androidx.core.content.ContextCompat
import androidx.lifecycle.lifecycleScope
import androidx.recyclerview.widget.DividerItemDecoration
import androidx.recyclerview.widget.LinearLayoutManager
import androidx.recyclerview.widget.RecyclerView
import com.legacypilot.control.databinding.ActivityMainBinding
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.launch
import kotlinx.coroutines.withContext
import org.json.JSONObject
import java.util.Locale

class MainActivity : AppCompatActivity() {

    private lateinit var binding: ActivityMainBinding
    private val bridgeClient = BridgeClient()
    private val serviceAdapter = ServiceAdapter()
    private lateinit var logAdapter: LogAdapter

    private var latestSnapshot: BridgeSnapshot? = null
    private var lastRenderedServices: List<ServiceState>? = null
    private var actionInFlight = false
    private var filterMode = FilterMode.ALL
    private var lastLoadedLogVersion: String? = null
    private var logByteOffset: Long? = null
    private var lastLogFetchMonoMs: Long = 0L
    private var logFetchInFlight = false
    private var logAutoScroll = true

    private enum class FilterMode {
        ALL,
        RUNNING,
        EXPECTED,
    }

    private val prefs by lazy {
        getSharedPreferences("legacypilot_control", Context.MODE_PRIVATE)
    }

    private fun getBridgeUrl(): String {
        return prefs.getString("bridge_url", getString(R.string.default_bridge_url))
            ?: getString(R.string.default_bridge_url)
    }

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        binding = ActivityMainBinding.inflate(layoutInflater)
        setContentView(binding.root)
        logAdapter = LogAdapter(this)

        binding.tvBridgeUrl.text = getBridgeUrl()
        binding.scrollRoot.post { binding.scrollRoot.scrollTo(0, 0) }

        binding.rvServices.apply {
            layoutManager = LinearLayoutManager(this@MainActivity)
            adapter = serviceAdapter
            itemAnimator = null
            addItemDecoration(
                DividerItemDecoration(this@MainActivity, DividerItemDecoration.VERTICAL)
            )
        }

        val logLayoutManager = LinearLayoutManager(this@MainActivity).apply {
            stackFromEnd = true
        }
        binding.rvLogs.apply {
            layoutManager = logLayoutManager
            adapter = logAdapter
            itemAnimator = null
            setHasFixedSize(false)
            addOnItemTouchListener(object : RecyclerView.SimpleOnItemTouchListener() {
                override fun onInterceptTouchEvent(rv: RecyclerView, e: MotionEvent): Boolean {
                    when (e.actionMasked) {
                        MotionEvent.ACTION_DOWN, MotionEvent.ACTION_MOVE -> {
                            rv.parent?.requestDisallowInterceptTouchEvent(true)
                        }
                        MotionEvent.ACTION_UP, MotionEvent.ACTION_CANCEL -> {
                            rv.parent?.requestDisallowInterceptTouchEvent(false)
                        }
                    }
                    return false
                }
            })
            addOnScrollListener(object : RecyclerView.OnScrollListener() {
                override fun onScrolled(recyclerView: RecyclerView, dx: Int, dy: Int) {
                    val lastVisible = logLayoutManager.findLastVisibleItemPosition()
                    val total = logAdapter.itemCount
                    logAutoScroll = total == 0 || lastVisible >= total - 3
                }
            })
        }

        binding.btnLogBottom.setOnClickListener {
            logAutoScroll = true
            val count = logAdapter.itemCount
            if (count > 0) {
                binding.rvLogs.scrollToPosition(count - 1)
            }
        }

        binding.btnEditUrl.setOnClickListener { showEditUrlDialog() }

        binding.btnStart.setOnClickListener {
            val payload = JSONObject().apply {
                put("benchMode", binding.switchBenchMode.isChecked)
                put("gpuOpp", selectedGpuOpp())
            }
            runControlAction("/api/start", payload, "Starting legacypilot...")
        }

        binding.btnStop.setOnClickListener {
            val payload = JSONObject().apply {
                put("restoreCameraHal", true)
            }
            runControlAction("/api/stop", payload, "Stopping legacypilot...")
        }

        binding.btnRestart.setOnClickListener {
            val payload = JSONObject().apply {
                put("benchMode", binding.switchBenchMode.isChecked)
                put("gpuOpp", selectedGpuOpp())
            }
            runControlAction("/api/restart", payload, "Restarting legacypilot...")
        }

        binding.chipGroupFilter.setOnCheckedStateChangeListener { _, checkedIds ->
            filterMode = when (checkedIds.firstOrNull()) {
                R.id.chipFilterActive -> FilterMode.RUNNING
                R.id.chipFilterExpected -> FilterMode.EXPECTED
                else -> FilterMode.ALL
            }
            lastRenderedServices = null
            latestSnapshot?.let { applyServiceFilter(it.services) }
        }
    }

    override fun onStart() {
        super.onStart()
        connectStream()
    }

    override fun onStop() {
        super.onStop()
        bridgeClient.stopStream()
    }

    private fun selectedGpuOpp(): Int {
        return when (binding.chipGroupOpp.checkedChipId) {
            R.id.chipOpp15 -> 15
            R.id.chipOppAuto -> -1
            else -> 10
        }
    }

    private fun connectStream() {
        val url = getBridgeUrl()
        binding.tvBridgeUrl.text = url
        lastLoadedLogVersion = null
        logByteOffset = null
        lastRenderedServices = null
        bridgeClient.startStream(
            url = url,
            onConnection = { state, error ->
                renderConnectionState(state, error)
            },
            onData = { snapshot ->
                latestSnapshot = snapshot
                renderSnapshot(snapshot)
            },
        )
    }

    private fun renderConnectionState(state: BridgeClient.ConnectionState, error: String?) {
        val (label, fgRes, bgRes) = when (state) {
            BridgeClient.ConnectionState.LIVE -> Triple(
                "LIVE SSE",
                R.color.status_green,
                R.color.status_green_bg,
            )
            BridgeClient.ConnectionState.CONNECTING -> Triple(
                "CONNECTING",
                R.color.status_amber,
                R.color.status_amber_bg,
            )
            BridgeClient.ConnectionState.OFFLINE -> Triple(
                "OFFLINE",
                R.color.status_red,
                R.color.status_red_bg,
            )
        }
        binding.tvStreamBadge.text = label
        binding.tvStreamBadge.setTextColor(ContextCompat.getColor(this, fgRes))
        binding.tvStreamBadge.backgroundTintList =
            ColorStateList.valueOf(ContextCompat.getColor(this, bgRes))

        if (state == BridgeClient.ConnectionState.OFFLINE && !error.isNullOrBlank()) {
            binding.tvLastAction.text = "Bridge unreachable: $error (retrying...)"
        }
    }

    private fun renderSnapshot(s: BridgeSnapshot) {
        val stateDotColor = when (s.state) {
            "RUNNING" -> R.color.status_green
            "STARTING", "STOPPING" -> R.color.status_amber
            else -> R.color.status_red
        }
        binding.viewStateDot.backgroundTintList =
            ColorStateList.valueOf(ContextCompat.getColor(this, stateDotColor))

        val pidSuffix = s.managerPid?.let { " • PID $it" } ?: ""
        binding.tvOpenpilotState.text = "${s.state}$pidSuffix"

        val oppLabel = when (val cur = s.gpuOppCurrent) {
            null -> "OPP ?"
            -1 -> "OPP Auto"
            else -> "OPP $cur"
        }
        binding.tvSystemVitals.text = String.format(
            Locale.US,
            "RAM %d%% • %.1f°C • %s",
            s.system.memoryUsagePercent,
            s.system.maxTempC,
            oppLabel,
        )

        if (!actionInFlight) {
            binding.tvLastAction.text = s.lastAction.ifBlank {
                if (s.managerOnline) "Streaming live managerState (#${s.seq})" else "managerd stopped"
            }
        }

        val busy = actionInFlight || s.state == "STARTING" || s.state == "STOPPING"
        binding.btnStart.isEnabled = !busy && !s.openpilotRunning
        binding.btnStop.isEnabled = !busy && s.openpilotRunning
        binding.btnRestart.isEnabled = !busy

        // Camera telemetry
        if (s.camera.online) {
            binding.tvCameraFps.text = String.format(Locale.US, "%.1f Hz", s.camera.fps)
            binding.tvCameraFps.setTextColor(ContextCompat.getColor(this, R.color.status_green))
            binding.tvCameraSub.text = String.format(Locale.US, "%.1f ms • #%d", s.camera.procTimeMs, s.camera.frameId)
        } else {
            binding.tvCameraFps.text = "-- Hz"
            binding.tvCameraFps.setTextColor(ContextCompat.getColor(this, R.color.text_muted))
            binding.tvCameraSub.text = "Offline"
        }

        // GPU Model telemetry
        if (s.model.online) {
            binding.tvModelFps.text = String.format(Locale.US, "%.1f Hz", s.model.fps)
            val colorRes = if (s.model.fps >= 18.5) R.color.status_green else R.color.status_amber
            binding.tvModelFps.setTextColor(ContextCompat.getColor(this, colorRes))
            binding.tvModelSub.text = String.format(
                Locale.US,
                "%.1f ms • %.1f%% drop",
                s.model.execTimeMs,
                s.model.frameDropPerc,
            )
        } else {
            binding.tvModelFps.text = "-- Hz"
            binding.tvModelFps.setTextColor(ContextCompat.getColor(this, R.color.text_muted))
            binding.tvModelSub.text = "Offline"
        }

        // Panda telemetry
        if (s.panda.online) {
            val typeLabel = when (s.panda.type) {
                "blackPanda" -> "Black"
                "whitePanda" -> "White"
                "greyPanda" -> "Grey"
                "redPanda" -> "Red"
                "redPandaV2" -> "Red v2"
                "uno" -> "Uno"
                "dos" -> "Dos"
                else -> s.panda.type.replaceFirstChar { it.uppercase() }
            }
            binding.tvPandaStatus.text = typeLabel
            val colorRes = if (s.panda.faults.isEmpty()) R.color.status_green else R.color.status_amber
            binding.tvPandaStatus.setTextColor(ContextCompat.getColor(this, colorRes))
            val volts = s.panda.voltageMv / 1000.0
            val ign = if (s.panda.ignitionLine || s.panda.ignitionCan) "IGN" else "no ign"
            binding.tvPandaSub.text = String.format(Locale.US, "%.1fV • %s", volts, ign)
        } else {
            binding.tvPandaStatus.text = "Offline"
            binding.tvPandaStatus.setTextColor(ContextCompat.getColor(this, R.color.text_muted))
            binding.tvPandaSub.text = if (s.openpilotRunning) "Waiting USB" else "Stopped"
        }

        // Services list (skip DiffUtil + layout when unchanged)
        val activeLabel = "${s.activeCount} / ${s.totalCount} active"
        if (binding.tvActiveCount.text != activeLabel) {
            binding.tvActiveCount.text = activeLabel
            val badgeColor = if (s.activeCount > 0) R.color.status_green else R.color.status_gray
            binding.tvActiveCount.setTextColor(ContextCompat.getColor(this, badgeColor))
        }
        if (s.services != lastRenderedServices) {
            lastRenderedServices = s.services
            applyServiceFilter(s.services)
        }

        // Logs (incremental byte-offset delta fetch, throttled >= 2s)
        maybeRefreshLogs(s.logVersion, s.logSize)
    }

    private fun maybeRefreshLogs(version: String, logSize: Long) {
        if (logSize == 0L || version == "0:0") {
            if (logAdapter.itemCount > 0) {
                logAdapter.clear()
                updateLogCountUi()
            }
            lastLoadedLogVersion = version
            logByteOffset = 0L
            return
        }
        if (version == lastLoadedLogVersion || logFetchInFlight) return
        val now = SystemClock.elapsedRealtime()
        if (logByteOffset != null && (now - lastLogFetchMonoMs) < 2000L) return

        val reqOffset = if (logByteOffset != null && logSize < logByteOffset!!) null else logByteOffset
        logFetchInFlight = true
        lastLogFetchMonoMs = now
        lifecycleScope.launch {
            val result = withContext(Dispatchers.IO) {
                bridgeClient.fetchLogs(offset = reqOffset, limit = LogAdapter.MAX_LINES)
            }
            logFetchInFlight = false
            result.onSuccess { resp ->
                lastLoadedLogVersion = resp.version
                logByteOffset = resp.nextOffset
                if (resp.reset) {
                    logAdapter.replaceAll(resp.lines)
                } else if (resp.lines.isNotEmpty()) {
                    logAdapter.appendLines(resp.lines)
                }
                updateLogCountUi()
                if (logAutoScroll && logAdapter.itemCount > 0) {
                    binding.rvLogs.scrollToPosition(logAdapter.itemCount - 1)
                }
            }
        }
    }

    private fun updateLogCountUi() {
        val count = logAdapter.itemCount
        binding.tvLogCount.text = "$count / ${LogAdapter.MAX_LINES}"
        binding.tvLogsEmpty.visibility = if (count == 0) View.VISIBLE else View.GONE
    }

    private fun applyServiceFilter(services: List<ServiceState>) {
        val filtered = when (filterMode) {
            FilterMode.ALL -> services
            FilterMode.RUNNING -> services.filter { it.running }
            FilterMode.EXPECTED -> services.filter { it.shouldBeRunning || it.running }
        }
        serviceAdapter.submitList(filtered)
    }

    private fun runControlAction(endpoint: String, payload: JSONObject, statusMessage: String) {
        if (actionInFlight) return
        actionInFlight = true
        binding.btnStart.isEnabled = false
        binding.btnStop.isEnabled = false
        binding.btnRestart.isEnabled = false
        binding.tvLastAction.text = statusMessage

        lifecycleScope.launch {
            val result = withContext(Dispatchers.IO) {
                bridgeClient.sendControlAction(endpoint, payload)
            }
            actionInFlight = false
            result.onFailure { err ->
                Toast.makeText(
                    this@MainActivity,
                    "Action failed: ${err.localizedMessage}",
                    Toast.LENGTH_LONG,
                ).show()
                binding.tvLastAction.text = "Error: ${err.localizedMessage}"
            }
            latestSnapshot?.let { renderSnapshot(it) }
        }
    }

    private fun showEditUrlDialog() {
        val input = EditText(this).apply {
            setText(getBridgeUrl())
            setSelection(text.length)
            setPadding(48, 32, 48, 32)
        }
        AlertDialog.Builder(this)
            .setTitle("Bridge URL")
            .setMessage("HTTP address of manager_bridge.py inside infinix-lxc-legacypilot")
            .setView(input)
            .setPositiveButton("Save") { _, _ ->
                val updated = input.text.toString().trim().trimEnd('/')
                if (updated.startsWith("http://") || updated.startsWith("https://")) {
                    prefs.edit().putString("bridge_url", updated).apply()
                    connectStream()
                } else {
                    Toast.makeText(this, "URL must start with http:// or https://", Toast.LENGTH_SHORT).show()
                }
            }
            .setNegativeButton("Cancel", null)
            .show()
    }
}
