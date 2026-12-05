package org.jointheleague.xdrive

import android.annotation.SuppressLint
import android.app.Notification
import android.app.NotificationChannel
import android.app.NotificationManager
import android.app.Service
import android.content.Intent
import android.content.pm.ServiceInfo
import android.media.AudioFormat
import android.media.AudioRecord
import android.media.MediaRecorder
import android.os.Build
import android.os.IBinder
import org.json.JSONObject
import java.io.BufferedInputStream
import java.io.ByteArrayOutputStream
import java.io.OutputStream
import java.net.ServerSocket
import java.net.Socket
import java.net.URLDecoder
import java.nio.ByteBuffer
import java.nio.ByteOrder
import kotlin.concurrent.thread

/**
 * The phone as the robot's audio device, over HTTP on port 8090 (Wi-Fi, or
 * `adb forward tcp:8090 tcp:8090` over USB). A foreground service so it keeps
 * running with the screen off.
 *
 *   GET  /health               {"ok":true, "tts":true, ...}
 *   POST /say                  body: text, or JSON {"text": "..."}; spoken aloud
 *   POST /play                 body: a sound file (WAV/MP3/OGG); played aloud
 *   GET  /mic.wav?secs=3       record the microphone (16 kHz mono 16-bit) and return a WAV
 *   GET  /heard?since=ID       JSON list of events after ID: what was heard, said, and done.
 *                              &agent=NAME: an agent is polling; while it keeps polling (every < 6 s), utterances
 *                              other than "stop" are handed to it as "handoff" events instead of the keyword rules
 *   POST /show                 body: text, or JSON {"text": "..."}; shown on the phone's screen
 *   GET  /log                  the log as a live web page (same as the app's Log screen)
 *   GET  /log.jsonl            the whole log file, one JSON event a line (kept across restarts)
 *   POST /trace                an agent's step into the log: {"kind": "think"|"plan"|"tool"|"result"|"said"|...,
 *                              "text": "...", "detail": "...", "turn": N (the /heard turn it answers), "source": "agent"}
 */
class AudioService : Service() {
    companion object {
        const val PORT = 8090
        const val RATE = 16000
        private const val CHANNEL = "xdrive"
        @Volatile var running = false
        @Volatile var micBusy = false
    }

    private var server: ServerSocket? = null

    override fun onBind(intent: Intent?): IBinder? = null

    override fun onCreate() {
        super.onCreate()
        Hub.init(this)
        val nm = getSystemService(NotificationManager::class.java)
        if (Build.VERSION.SDK_INT >= 26)
            nm.createNotificationChannel(NotificationChannel(CHANNEL, "Robot audio", NotificationManager.IMPORTANCE_LOW))
        val b = if (Build.VERSION.SDK_INT >= 26) Notification.Builder(this, CHANNEL) else @Suppress("DEPRECATION") Notification.Builder(this)
        val n = b.setContentTitle("League XDrive")
            .setContentText("Audio API on port $PORT")
            .setSmallIcon(R.drawable.ic_robot)
            .setOngoing(true)
            .build()
        if (Build.VERSION.SDK_INT >= 29) startForeground(1, n, ServiceInfo.FOREGROUND_SERVICE_TYPE_MICROPHONE)
        else startForeground(1, n)
        running = true
        thread(name = "http", isDaemon = true) { serve() }
    }

    override fun onStartCommand(intent: Intent?, flags: Int, startId: Int) = START_STICKY

    override fun onDestroy() {
        running = false
        server?.close()
        super.onDestroy()
    }

    private fun serve() {
        try {
            val s = ServerSocket(PORT)
            server = s
            while (running) {
                val c = s.accept()
                thread(isDaemon = true) { c.use { handle(it) } }
            }
        } catch (e: Exception) {
            if (running) Hub.log("error", "audio API: ${e.shortText()}")
        }
    }

    private fun handle(sock: Socket) {
        sock.soTimeout = 30000
        val inp = BufferedInputStream(sock.getInputStream())
        val out = sock.getOutputStream()
        try {
            val requestLine = readLine(inp) ?: return
            val parts = requestLine.split(" ")
            if (parts.size < 2) return
            val method = parts[0]
            val full = parts[1]
            val path = full.substringBefore('?')
            val query = full.substringAfter('?', "").split('&').filter { it.contains('=') }
                .associate { URLDecoder.decode(it.substringBefore('='), "UTF-8") to URLDecoder.decode(it.substringAfter('='), "UTF-8") }
            val headers = mutableMapOf<String, String>()
            while (true) {
                val h = readLine(inp) ?: break
                if (h.isEmpty()) break
                headers[h.substringBefore(':').trim().lowercase()] = h.substringAfter(':').trim()
            }
            val len = headers["content-length"]?.toIntOrNull() ?: 0
            val body = ByteArray(len)
            var got = 0
            while (got < len) { val r = inp.read(body, got, len - got); if (r < 0) break; got += r }

            when ("$method $path") {
                "GET /health", "GET /" -> json(out, JSONObject()
                    .put("ok", true).put("app", "League XDrive").put("tts", Hub.ttsReady())
                    .put("speaking", Hub.isSpeaking()).put("mic_busy", micBusy)
                    .put("robot_reachable", Hub.latest?.reachable)
                    .put("agent", if (Hub.agentConnected()) Hub.agentName else JSONObject.NULL)
                    .put("last_event", Hub.events.lastOrNull()?.id ?: 0)
                    .put("endpoints", "GET /health, POST /say, POST /play, GET /mic.wav?secs=N, GET /heard?since=ID, POST /show, GET /log, GET /log.jsonl, POST /trace"))
                "POST /say" -> { val t = textOf(body, headers); Hub.say(t); json(out, JSONObject().put("ok", true).put("said", t)) }
                "POST /show" -> { val t = textOf(body, headers); Hub.robotMessage = t; Hub.log("shown", t); json(out, JSONObject().put("ok", true)) }
                "POST /play" -> {
                    val type = headers["content-type"] ?: ""
                    val suffix = when { type.contains("mpeg") -> ".mp3"; type.contains("ogg") -> ".ogg"; else -> ".wav" }
                    Hub.play(body, suffix); json(out, JSONObject().put("ok", true).put("bytes", body.size))
                }
                "GET /heard" -> {
                    query["agent"]?.let { name ->
                        if (!Hub.agentConnected() || Hub.agentName != name) Hub.log("agent", "agent “$name” connected: it now answers what is heard")
                        Hub.agentPollAt = System.currentTimeMillis(); Hub.agentName = name
                    }
                    json(out, JSONObject().put("events",
                    Hub.eventsSince(query["since"]?.toLongOrNull() ?: 0, debug = query["debug"] == "1")))
                }
                "GET /log" -> reply(out, 200, "text/html; charset=utf-8", LogPage.HTML.toByteArray())
                "GET /log.jsonl" -> reply(out, 200, "application/x-ndjson", Hub.logFile()?.takeIf { it.exists() }?.readBytes() ?: ByteArray(0))
                "POST /trace" -> {
                    val o = JSONObject(body.decodeToString())
                    val kind = o.optString("kind", "think")
                    val turn = o.optLong("turn", 0)
                    val src = o.optString("source", "agent")
                    if (kind == "said" || o.optBoolean("speak")) Hub.say(o.optString("text"), turn = turn, source = src)    // spoken and logged
                    else Hub.log(kind, o.optString("text"), turn, o.optString("detail"), src, o.optBoolean("debug", false))
                    json(out, JSONObject().put("ok", true).put("id", Hub.events.lastOrNull()?.id ?: 0))
                }
                "GET /mic.wav" -> {
                    val secs = (query["secs"]?.toDoubleOrNull() ?: 3.0).coerceIn(0.1, 30.0)
                    val wav = record(secs)
                    if (wav == null) reply(out, 409, "text/plain", "microphone busy or not allowed\n".toByteArray())
                    else reply(out, 200, "audio/wav", wav)
                }
                else -> reply(out, 404, "text/plain", "not found\n".toByteArray())
            }
        } catch (e: Exception) {
            try { reply(out, 500, "text/plain", "${e.shortText()}\n".toByteArray()) } catch (_: Exception) {}
        }
    }

    private fun textOf(body: ByteArray, headers: Map<String, String>): String {
        val s = body.decodeToString().trim()
        return if (headers["content-type"]?.contains("json") == true || s.startsWith("{"))
            JSONObject(s).optString("text") else s
    }

    @SuppressLint("MissingPermission")   // the service only starts once RECORD_AUDIO is granted
    private fun record(secs: Double): ByteArray? {
        synchronized(this) {
            if (micBusy) return null
            micBusy = true
        }
        Hub.log("mic", "recording %.1f s for the API".format(secs))
        try {
            val min = AudioRecord.getMinBufferSize(RATE, AudioFormat.CHANNEL_IN_MONO, AudioFormat.ENCODING_PCM_16BIT)
            val rec = AudioRecord(MediaRecorder.AudioSource.VOICE_RECOGNITION, RATE,
                AudioFormat.CHANNEL_IN_MONO, AudioFormat.ENCODING_PCM_16BIT, maxOf(min, RATE))
            if (rec.state != AudioRecord.STATE_INITIALIZED) { rec.release(); return null }
            val total = (secs * RATE).toInt() * 2
            val pcm = ByteArrayOutputStream(total)
            val buf = ByteArray(4096)
            rec.startRecording()
            while (pcm.size() < total) {
                val n = rec.read(buf, 0, minOf(buf.size, total - pcm.size()))
                if (n <= 0) break
                pcm.write(buf, 0, n)
            }
            rec.stop(); rec.release()
            return wav(pcm.toByteArray())
        } finally {
            micBusy = false
        }
    }

    private fun wav(pcm: ByteArray): ByteArray {
        val h = ByteBuffer.allocate(44).order(ByteOrder.LITTLE_ENDIAN)
        h.put("RIFF".toByteArray()).putInt(36 + pcm.size).put("WAVE".toByteArray())
        h.put("fmt ".toByteArray()).putInt(16).putShort(1).putShort(1).putInt(RATE).putInt(RATE * 2).putShort(2).putShort(16)
        h.put("data".toByteArray()).putInt(pcm.size)
        return h.array() + pcm
    }

    private fun json(out: OutputStream, o: JSONObject) = reply(out, 200, "application/json", (o.toString() + "\n").toByteArray())

    private fun reply(out: OutputStream, code: Int, type: String, body: ByteArray) {
        val reason = when (code) { 200 -> "OK"; 404 -> "Not Found"; 409 -> "Conflict"; else -> "Error" }
        out.write(("HTTP/1.1 $code $reason\r\nContent-Type: $type\r\nContent-Length: ${body.size}\r\n" +
                "Access-Control-Allow-Origin: *\r\nConnection: close\r\n\r\n").toByteArray())
        out.write(body)
        out.flush()
    }

    private fun readLine(inp: BufferedInputStream): String? {
        val sb = StringBuilder()
        while (true) {
            val c = inp.read()
            if (c < 0) return if (sb.isEmpty()) null else sb.toString()
            if (c == '\n'.code) return sb.toString().trimEnd('\r')
            sb.append(c.toChar())
            if (sb.length > 8192) return sb.toString()
        }
    }
}
