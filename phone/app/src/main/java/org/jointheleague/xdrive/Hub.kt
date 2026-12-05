package org.jointheleague.xdrive

import android.content.Context
import android.media.AudioAttributes
import android.media.MediaPlayer
import android.os.Bundle
import android.speech.tts.TextToSpeech
import android.speech.tts.UtteranceProgressListener
import org.json.JSONArray
import org.json.JSONObject
import java.io.File
import java.util.Locale
import java.util.concurrent.CopyOnWriteArrayList
import java.util.concurrent.atomic.AtomicLong

/**
 * State shared by the screen and the phone's HTTP API (AudioService):
 * the speaker (text to speech, sound files), the log of what was heard and
 * said, and messages the robot pushed to the screen.
 */
object Hub {
    /**
     * One line of the log. [turn] groups everything done about one utterance
     * (heard -> parse -> decide -> action -> result -> said); 0 = not part of a turn.
     * [source] is "phone" for this app's own steps, or whoever posted it to /trace
     * (an agent's thinking and tool calls). [debug] lines are hidden by default.
     */
    data class Event(val id: Long, val t: Long, val kind: String, val text: String,
                     val turn: Long = 0, val detail: String = "", val source: String = "phone", val debug: Boolean = false) {
        fun json(): JSONObject = JSONObject().put("id", id).put("t", t / 1000.0).put("kind", kind).put("text", text)
            .put("turn", turn).put("detail", detail).put("source", source).put("debug", debug)
    }

    private val nextId = AtomicLong(1)
    private val nextTurn = AtomicLong(1)
    private val writer = java.util.concurrent.Executors.newSingleThreadExecutor()
    private var logFile: File? = null

    fun newTurn(): Long = nextTurn.getAndIncrement()
    val events = CopyOnWriteArrayList<Event>()
    val listeners = CopyOnWriteArrayList<() -> Unit>()

    /** Called with true when the phone starts talking or playing, false when it stops (so the mic can pause). */
    val speakingListeners = CopyOnWriteArrayList<(Boolean) -> Unit>()

    @Volatile var latest: RobotSnapshot? = null
    /** When an agent last polled GET /heard?agent=NAME; while recent, utterances are handed to it. */
    @Volatile var agentPollAt = 0L
    @Volatile var agentName = ""
    fun agentConnected() = System.currentTimeMillis() - agentPollAt < 6000
    @Volatile var robotMessage: String = ""        // set by POST /show

    private var tts: TextToSpeech? = null
    @Volatile private var ttsReady = false
    private var player: MediaPlayer? = null
    private lateinit var app: Context

    fun init(ctx: Context) {
        if (::app.isInitialized) return
        app = ctx.applicationContext
        logFile = File(app.filesDir, "log.jsonl").also { f -> if (f.length() > 4_000_000) f.renameTo(File(app.filesDir, "log.old.jsonl")) }
        tts = TextToSpeech(app) { status ->
            ttsReady = status == TextToSpeech.SUCCESS
            if (ttsReady) {
                tts?.language = Locale.US
                tts?.setOnUtteranceProgressListener(object : UtteranceProgressListener() {
                    override fun onStart(id: String?) = speaking(true)
                    override fun onDone(id: String?) = speaking(false)
                    @Deprecated("old API") override fun onError(id: String?) = speaking(false)
                })
            }
        }
    }

    fun log(kind: String, text: String, turn: Long = 0, detail: String = "",
            source: String = "phone", debug: Boolean = false): Event {
        val e = Event(nextId.getAndIncrement(), System.currentTimeMillis(), kind, text, turn, detail, source, debug)
        events += e
        while (events.size > 1000) events.removeAt(0)
        logFile?.let { f -> writer.execute { try { f.appendText(e.json().toString() + "\n") } catch (_: Exception) {} } }
        listeners.forEach { it() }
        return e
    }

    fun eventsSince(id: Long, debug: Boolean = true): JSONArray = JSONArray().also { a ->
        events.filter { it.id > id && (debug || !it.debug) }.forEach { a.put(it.json()) }
    }

    fun logFile(): File? = logFile

    fun say(text: String, flush: Boolean = false, turn: Long = 0, source: String = "phone") {
        log("said", text, turn, source = source)
        val t = tts
        if (t == null || !ttsReady) return
        val params = Bundle()
        t.speak(text, if (flush) TextToSpeech.QUEUE_FLUSH else TextToSpeech.QUEUE_ADD, params, "u${System.nanoTime()}")
    }

    fun ttsReady() = ttsReady

    /** Play a sound file (WAV, MP3, OGG: whatever MediaPlayer reads) through the speaker. */
    fun play(bytes: ByteArray, suffix: String = ".snd") {
        val f = File.createTempFile("play", suffix, app.cacheDir)
        f.writeBytes(bytes)
        player?.release()
        player = MediaPlayer().apply {
            setAudioAttributes(AudioAttributes.Builder()
                .setUsage(AudioAttributes.USAGE_ASSISTANT)
                .setContentType(AudioAttributes.CONTENT_TYPE_SPEECH).build())
            setDataSource(f.absolutePath)
            setOnCompletionListener { speaking(false); it.release(); f.delete(); if (player === it) player = null }
            prepare()
            speaking(true)
            start()
        }
        log("played", "${bytes.size} bytes")
    }

    private fun speaking(on: Boolean) = speakingListeners.forEach { it(on) }

    fun isSpeaking() = (tts?.isSpeaking == true) || (player?.isPlaying == true)
}
