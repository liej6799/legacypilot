package com.legacypilot.nativeapp

import android.app.ActivityManager
import android.app.Application
import android.app.ApplicationExitInfo
import android.os.Build
import android.util.AtomicFile
import android.util.Log
import org.json.JSONObject
import java.io.File
import java.io.IOException
import java.io.InputStream
import java.io.OutputStream

class LegacyPilotApplication : Application() {
    override fun onCreate() {
        super.onCreate()
        Thread(TombstoneCollector(this)::recover, "LP-tombstoned").start()
    }
}

/** Copies the app's Android crash history into private storage after a process restart. */
internal class TombstoneCollector(private val app: Application) {
    private val root = File(app.filesDir, "tombstones")

    fun recover() {
        try {
            val manager = app.getSystemService(ActivityManager::class.java)
            scan(manager)
            // Android can publish the exit record or its tombstone shortly after the app restarts.
            Thread.sleep(2000)
            scan(manager)
        } catch (error: Exception) {
            Log.w(TAG, "Could not read native exit history", error)
        }
    }

    private fun scan(manager: ActivityManager) {
        manager.getHistoricalProcessExitReasons(null, 0, 0)
            .filter { it.reason == ApplicationExitInfo.REASON_CRASH_NATIVE }
            .sortedByDescending { it.timestamp }
            .take(MAX_REPORTS)
            .forEach(::recoverReport)
        prune()
    }

    private fun recoverReport(exit: ApplicationExitInfo) {
        val id = "${exit.timestamp}-${exit.pid}"
        val directory = File(root, id)
        try {
            if (!directory.mkdirs() && !directory.isDirectory) throw IOException("cannot create report directory")
            val metadata = AtomicFile(File(directory, "report.json"))
            val previous = if (metadata.baseFile.isFile) {
                JSONObject(metadata.readFully().toString(Charsets.UTF_8))
            } else {
                null
            }
            val status = previous?.optString("traceStatus")
            if (status in setOf("saved", "too_large", "unsupported")) return

            val trace = AtomicFile(File(directory, "tombstone.pb"))
            val traceStatus = when {
                Build.VERSION.SDK_INT < Build.VERSION_CODES.S -> "unsupported"
                trace.baseFile.isFile -> "saved"
                else -> recoverTrace(exit, trace)
            }
            if (traceStatus != status) {
                val report = JSONObject()
                    .put("reason", "native_crash")
                    .put("timestampMs", exit.timestamp)
                    .put("pid", exit.pid)
                    .put("processName", exit.processName)
                    .put("status", exit.status)
                    .put("description", exit.description ?: JSONObject.NULL)
                    .put("traceStatus", traceStatus)
                    .put("traceFile", if (traceStatus == "saved") trace.baseFile.name else JSONObject.NULL)
                writeAtomically(metadata) { it.write(report.toString(2).toByteArray(Charsets.UTF_8)) }
                Log.i(TAG, "Recovered native crash $id (trace $traceStatus)")
            }
        } catch (error: Exception) {
            Log.w(TAG, "Could not retain native crash $id", error)
        }
    }

    private fun recoverTrace(exit: ApplicationExitInfo, trace: AtomicFile): String {
        try {
            exit.traceInputStream?.use { input ->
                writeAtomically(trace) { output -> copyTrace(input, output) }
                return "saved"
            }
        } catch (_: TraceTooLarge) {
            return "too_large"
        } catch (error: IOException) {
            Log.w(TAG, "Native tombstone trace could not be read", error)
        }
        return "unavailable"
    }

    private fun copyTrace(input: InputStream, output: OutputStream) {
        val buffer = ByteArray(64 * 1024)
        var total = 0
        while (true) {
            val size = input.read(buffer)
            if (size < 0) break
            total += size
            if (total > MAX_TRACE_BYTES) throw TraceTooLarge()
            output.write(buffer, 0, size)
        }
        if (total == 0) throw IOException("empty tombstone trace")
    }

    private fun writeAtomically(file: AtomicFile, write: (OutputStream) -> Unit) {
        val output = file.startWrite()
        try {
            write(output)
            file.finishWrite(output)
        } catch (error: Exception) {
            file.failWrite(output)
            throw error
        }
    }

    private fun prune() {
        root.listFiles().orEmpty()
            .filter { it.isDirectory && REPORT_ID.matches(it.name) }
            .sortedByDescending { it.name.substringBefore('-').toLong() }
            .drop(MAX_REPORTS)
            .forEach { it.deleteRecursively() }
    }

    private class TraceTooLarge : IOException()

    companion object {
        private const val TAG = "LP_TOMBSTONED"
        private const val MAX_REPORTS = 16
        private const val MAX_TRACE_BYTES = 8 * 1024 * 1024
        private val REPORT_ID = Regex("[0-9]{1,18}-[0-9]+")
    }
}
