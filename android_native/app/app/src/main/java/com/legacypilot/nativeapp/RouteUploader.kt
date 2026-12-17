package com.legacypilot.nativeapp

import android.content.Context
import android.provider.Settings
import android.security.keystore.KeyGenParameterSpec
import android.security.keystore.KeyProperties
import android.util.Base64
import android.util.Log
import org.apache.commons.compress.compressors.bzip2.BZip2CompressorOutputStream
import org.json.JSONObject
import java.io.File
import java.io.IOException
import java.io.OutputStream
import java.net.HttpURLConnection
import java.net.URI
import java.net.URLEncoder
import java.security.KeyPairGenerator
import java.security.KeyStore
import java.security.PrivateKey
import java.security.Signature
import java.util.concurrent.Executors
import java.util.concurrent.TimeUnit

/** Off-road upload of closed route segments to an explicitly configured server. */
internal class RouteUploader(context: Context, private val offroad: () -> Boolean) : AutoCloseable {
    private val app = context.applicationContext
    private val executor = Executors.newSingleThreadScheduledExecutor()
    private val serverFile = File(app.filesDir, "connect-killer-url")
    private val routes = File(app.filesDir, "routes")
    private val receipts = app.getSharedPreferences("route_upload_receipts", Context.MODE_PRIVATE)
    private val devices = app.getSharedPreferences("route_upload_devices", Context.MODE_PRIVATE)

    init {
        executor.scheduleWithFixedDelay(::uploadNext, 0, 15, TimeUnit.SECONDS)
    }

    override fun close() {
        executor.shutdownNow()
    }

    private fun uploadNext() {
        try {
            if (!serverFile.isFile || !offroad()) return
            val server = URI(serverFile.readText().trim().trimEnd('/'))
            require(server.host != null && server.userInfo == null && server.path.isEmpty() &&
                server.query == null && server.fragment == null)
            require(server.scheme == "https" || (server.scheme == "http" &&
                server.host in setOf("127.0.0.1", "100.96.45.27")))
            val origin = server.toString()
            val segmentDirs = routes.listFiles().orEmpty().filter {
                it.isDirectory && SEGMENT.matches(it.name) && !File(it, "android-rlog.lock").exists()
            }.sortedByDescending { it.name }
            for (name in listOf("qlog", "rlog")) {
                for (segment in segmentDirs) {
                    if (!offroad() || Thread.currentThread().isInterrupted) return
                    val source = File(segment, name)
                    val receipt = "$origin/${segment.name}/$name"
                    if (!source.isFile || source.length() == 0L || receipts.getBoolean(receipt, false)) continue
                    val keyStore = KeyStore.getInstance("AndroidKeyStore").apply { load(null) }
                    if (!keyStore.containsAlias(KEY_ALIAS)) {
                        KeyPairGenerator.getInstance(KeyProperties.KEY_ALGORITHM_RSA, "AndroidKeyStore")
                            .apply {
                                initialize(KeyGenParameterSpec.Builder(KEY_ALIAS, KeyProperties.PURPOSE_SIGN)
                                    .setKeySize(2048)
                                    .setDigests(KeyProperties.DIGEST_SHA256)
                                    .setSignaturePaddings(KeyProperties.SIGNATURE_PADDING_RSA_PKCS1)
                                    .build())
                            }.generateKeyPair()
                    }
                    val key = keyStore.getKey(KEY_ALIAS, null) as PrivateKey
                    val dongle = devices.getString(origin, null) ?: register(origin, key, keyStore).also {
                        devices.edit().putString(origin, it).commit()
                    }
                    try {
                        upload(server, dongle, key, source)
                    } catch (error: HttpFailure) {
                        if (error.stage == "upload URL" && error.status == 401) {
                            devices.edit().remove(origin).commit()
                        }
                        throw error
                    }
                    check(receipts.edit().putBoolean(receipt, true).commit())
                    Log.i(TAG, "Uploaded ${segment.name}/$name.bz2")
                    return
                }
            }
        } catch (_: InterruptedException) {
            Thread.currentThread().interrupt()
        } catch (error: Exception) {
            // Identity tokens and signed URLs must stay out of Android logs.
            Log.w(TAG, "Upload deferred: ${if (error is HttpFailure) error.message else error.javaClass.simpleName}")
        }
    }

    private fun register(origin: String, key: PrivateKey, store: KeyStore): String {
        val publicKey = Base64.encodeToString(store.getCertificate(KEY_ALIAS).publicKey.encoded, Base64.NO_WRAP)
        val pem = "-----BEGIN PUBLIC KEY-----\n${publicKey.chunked(64).joinToString("\n")}\n-----END PUBLIC KEY-----\n"
        val serial = Settings.Secure.getString(app.contentResolver, Settings.Secure.ANDROID_ID)
        val claims = JSONObject().put("register", true)
        val query = mapOf("imei" to "", "imei2" to "", "serial" to serial, "public_key" to pem,
            "register_token" to token(key, claims)).entries.joinToString("&") { (name, value) ->
                "$name=${URLEncoder.encode(value, "UTF-8")}"
            }
        val dongle = JSONObject(http(URI("$origin/v2/pilotauth/?$query"), "POST", "registration")).getString("dongle_id")
        check(Regex("[a-f0-9]{16}").matches(dongle))
        return dongle
    }

    private fun upload(server: URI, dongle: String, key: PrivateKey, source: File) {
        val segment = source.parentFile!!.name
        val fileName = "${source.name}.bz2"
        val path = URLEncoder.encode("$segment/$fileName", "UTF-8")
        val auth = "JWT " + token(key, JSONObject().put("identity", dongle))
        val request = URI("$server/v1.4/$dongle/upload_url/?path=$path")
        val result = JSONObject(http(request, "GET", "upload URL", mapOf("Authorization" to auth)))
        val destination = URI(result.getString("url"))
        val route = segment.substringBeforeLast("--")
        val index = segment.substringAfterLast("--")
        check(destination.scheme == server.scheme && destination.host == server.host &&
            destination.port == server.port && destination.userInfo == null &&
            destination.path == "/connectincoming/$dongle/$route/$index/$fileName")
        val headers = result.getJSONObject("headers")
        val compressed = File.createTempFile("route-upload-", ".bz2", app.cacheDir)
        try {
            BZip2CompressorOutputStream(compressed.outputStream().buffered()).use { out ->
                source.inputStream().use { copyOffroad(it, out) }
            }
            http(destination, "PUT", "upload", mapOf(
                "Authorization" to headers.getString("Authorization"),
                "Content-Type" to "application/octet-stream"
            ), compressed)
        } finally {
            compressed.delete()
        }
    }

    private fun copyOffroad(input: java.io.InputStream, output: OutputStream) {
        val buffer = ByteArray(64 * 1024)
        while (true) {
            if (Thread.currentThread().isInterrupted || !offroad()) throw InterruptedException()
            val size = input.read(buffer)
            if (size < 0) return
            output.write(buffer, 0, size)
        }
    }

    private fun http(uri: URI, method: String, stage: String, headers: Map<String, String> = emptyMap(),
                     payload: File? = null): String {
        if (Thread.currentThread().isInterrupted || !offroad()) throw InterruptedException()
        val connection = uri.toURL().openConnection() as HttpURLConnection
        try {
            connection.instanceFollowRedirects = false
            connection.requestMethod = method
            connection.connectTimeout = 5000
            connection.readTimeout = 10000
            headers.forEach { (name, value) -> connection.setRequestProperty(name, value) }
            if (payload != null) {
                connection.doOutput = true
                connection.setFixedLengthStreamingMode(payload.length())
                connection.outputStream.use { output -> payload.inputStream().use { copyOffroad(it, output) } }
            }
            val status = connection.responseCode
            if (status !in 200..299) {
                val response = connection.errorStream?.bufferedReader()?.use { it.readText() }
                // Connect Killer queues the parser again when its storage already has the file.
                if (stage == "upload" && status == 403 && response == "Queued Worker") return response
                throw HttpFailure(stage, status)
            }
            return connection.inputStream.bufferedReader().use { it.readText() }
        } finally {
            connection.disconnect()
        }
    }

    private fun token(key: PrivateKey, claims: JSONObject): String {
        val now = System.currentTimeMillis() / 1000
        claims.put("nbf", now).put("iat", now).put("exp", now + 3600)
        val data = encode("""{"alg":"RS256","typ":"JWT"}""".toByteArray()) + "." +
            encode(claims.toString().toByteArray())
        val signature = Signature.getInstance("SHA256withRSA").apply {
            initSign(key)
            update(data.toByteArray())
        }
        return "$data.${encode(signature.sign())}"
    }

    private fun encode(data: ByteArray): String =
        Base64.encodeToString(data, Base64.URL_SAFE or Base64.NO_WRAP or Base64.NO_PADDING)

    private class HttpFailure(val stage: String, val status: Int) : IOException("$stage HTTP $status")

    companion object {
        private const val TAG = "LP_UPLOADER"
        private const val KEY_ALIAS = "legacypilot-route-uploader"
        private val SEGMENT = Regex("[0-9]{4}-[0-9]{2}-[0-9]{2}--[0-9]{2}-[0-9]{2}-[0-9]{2}--[0-9]+")
    }
}
