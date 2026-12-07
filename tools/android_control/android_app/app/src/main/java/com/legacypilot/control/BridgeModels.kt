package com.legacypilot.control

import org.json.JSONObject

data class ServiceState(
    val name: String,
    val pid: Int,
    val running: Boolean,
    val shouldBeRunning: Boolean,
    val exitCode: Int,
)

data class CameraStats(
    val online: Boolean,
    val fps: Double,
    val frameId: Long,
    val procTimeMs: Double,
)

data class ModelStats(
    val online: Boolean,
    val fps: Double,
    val frameId: Long,
    val execTimeMs: Double,
    val frameDropPerc: Double,
)

data class PandaStats(
    val online: Boolean,
    val count: Int,
    val type: String,
    val voltageMv: Int,
    val uptimeS: Int,
    val faults: List<String>,
    val txOverflow: Int,
    val rxOverflow: Int,
    val safetyModel: String,
    val ignitionLine: Boolean,
    val ignitionCan: Boolean,
)

data class SystemStats(
    val memoryUsagePercent: Int,
    val maxTempC: Double,
    val freeSpacePercent: Double,
)

data class LogResponse(
    val version: String,
    val limit: Int,
    val count: Int,
    val lines: List<String>,
) {
    companion object {
        fun fromJson(raw: String): LogResponse {
            val j = JSONObject(raw)
            val arr = j.optJSONArray("lines")
            val lines = buildList {
                if (arr != null) {
                    val total = arr.length()
                    val start = maxOf(0, total - LogAdapter.MAX_LINES)
                    for (i in start until total) {
                        add(arr.optString(i))
                    }
                }
            }
            return LogResponse(
                version = j.optString("version", "0:0"),
                limit = j.optInt("limit", LogAdapter.MAX_LINES),
                count = j.optInt("count", lines.size),
                lines = lines,
            )
        }
    }
}

data class BridgeSnapshot(
    val seq: Long,
    val timestampMs: Long,
    val state: String,
    val openpilotRunning: Boolean,
    val managerPid: Int?,
    val managerOnline: Boolean,
    val started: Boolean,
    val benchMode: Boolean,
    val gpuOpp: Int,
    val gpuOppCurrent: Int?,
    val lastAction: String,
    val activeCount: Int,
    val totalCount: Int,
    val services: List<ServiceState>,
    val camera: CameraStats,
    val model: ModelStats,
    val panda: PandaStats,
    val system: SystemStats,
    val logVersion: String,
    val logs: List<String>,
) {
    companion object {
        fun fromJson(raw: String): BridgeSnapshot {
            val j = JSONObject(raw)

            val servicesArr = j.optJSONArray("services")
            val services = buildList {
                if (servicesArr != null) {
                    for (i in 0 until servicesArr.length()) {
                        val s = servicesArr.getJSONObject(i)
                        add(
                            ServiceState(
                                name = s.optString("name", ""),
                                pid = s.optInt("pid", 0),
                                running = s.optBoolean("running", false),
                                shouldBeRunning = s.optBoolean("shouldBeRunning", false),
                                exitCode = s.optInt("exitCode", 0),
                            )
                        )
                    }
                }
            }

            val camJ = j.optJSONObject("camera") ?: JSONObject()
            val camera = CameraStats(
                online = camJ.optBoolean("online", false),
                fps = camJ.optDouble("fps", 0.0),
                frameId = camJ.optLong("frameId", 0L),
                procTimeMs = camJ.optDouble("procTimeMs", 0.0),
            )

            val modJ = j.optJSONObject("model") ?: JSONObject()
            val model = ModelStats(
                online = modJ.optBoolean("online", false),
                fps = modJ.optDouble("fps", 0.0),
                frameId = modJ.optLong("frameId", 0L),
                execTimeMs = modJ.optDouble("execTimeMs", 0.0),
                frameDropPerc = modJ.optDouble("frameDropPerc", 0.0),
            )

            val pandaJ = j.optJSONObject("panda") ?: JSONObject()
            val faultsArr = pandaJ.optJSONArray("faults")
            val faults = buildList {
                if (faultsArr != null) {
                    for (i in 0 until faultsArr.length()) {
                        add(faultsArr.optString(i))
                    }
                }
            }
            val panda = PandaStats(
                online = pandaJ.optBoolean("online", false),
                count = pandaJ.optInt("count", 0),
                type = pandaJ.optString("type", "unknown"),
                voltageMv = pandaJ.optInt("voltageMv", 0),
                uptimeS = pandaJ.optInt("uptimeS", 0),
                faults = faults,
                txOverflow = pandaJ.optInt("txOverflow", 0),
                rxOverflow = pandaJ.optInt("rxOverflow", 0),
                safetyModel = pandaJ.optString("safetyModel", "silent"),
                ignitionLine = pandaJ.optBoolean("ignitionLine", false),
                ignitionCan = pandaJ.optBoolean("ignitionCan", false),
            )

            val sysJ = j.optJSONObject("system") ?: JSONObject()
            val system = SystemStats(
                memoryUsagePercent = sysJ.optInt("memoryUsagePercent", 0),
                maxTempC = sysJ.optDouble("maxTempC", 0.0),
                freeSpacePercent = sysJ.optDouble("freeSpacePercent", 0.0),
            )

            val logsArr = j.optJSONArray("logs")
            val logs = buildList {
                if (logsArr != null) {
                    for (i in 0 until logsArr.length()) {
                        add(logsArr.optString(i))
                    }
                }
            }

            return BridgeSnapshot(
                seq = j.optLong("seq", 0L),
                timestampMs = j.optLong("timestampMs", 0L),
                state = j.optString("state", "STOPPED"),
                openpilotRunning = j.optBoolean("openpilotRunning", false),
                managerPid = if (j.isNull("managerPid")) null else j.optInt("managerPid"),
                managerOnline = j.optBoolean("managerOnline", false),
                started = j.optBoolean("started", false),
                benchMode = j.optBoolean("benchMode", true),
                gpuOpp = j.optInt("gpuOpp", 10),
                gpuOppCurrent = if (j.isNull("gpuOppCurrent")) null else j.optInt("gpuOppCurrent"),
                lastAction = j.optString("lastAction", ""),
                activeCount = j.optInt("activeCount", 0),
                totalCount = j.optInt("totalCount", 0),
                services = services,
                camera = camera,
                model = model,
                panda = panda,
                system = system,
                logVersion = j.optString("logVersion", "0:0"),
                logs = logs,
            )
        }
    }
}
