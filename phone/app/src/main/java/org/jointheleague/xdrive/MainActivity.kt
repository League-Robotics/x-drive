package org.jointheleague.xdrive

import android.Manifest
import android.app.Activity
import android.app.AlertDialog
import android.content.Intent
import android.content.pm.PackageManager
import android.graphics.Color
import android.media.AudioManager
import android.media.ToneGenerator
import android.os.Build
import android.os.Bundle
import android.os.Handler
import android.os.Looper
import android.speech.RecognitionListener
import android.speech.RecognizerIntent
import android.speech.SpeechRecognizer
import android.text.InputType
import android.view.WindowManager
import android.widget.Button
import android.widget.EditText
import android.widget.Switch
import android.widget.TextView
import java.net.Inet4Address
import java.net.NetworkInterface
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale
import kotlin.concurrent.thread

class MainActivity : Activity() {
    companion object {
        const val DEFAULT_ROBOT = "http://192.168.4.100"
        const val SESSION_QUIET_MS = 15_000L
        private const val POLL_MS = 1500L
        private const val REQ_PERMS = 1
    }

    private val ui = Handler(Looper.getMainLooper())
    private lateinit var tvLink: TextView
    private lateinit var tvIssues: TextView
    private lateinit var tvStatus: TextView
    private lateinit var tvLog: TextView
    private lateinit var tvServer: TextView
    private lateinit var tvPartial: TextView
    private lateinit var swHandsFree: Switch

    @Volatile private var robotUrl = DEFAULT_ROBOT
    @Volatile private var polling = false
    private var lastIssueKeys: Set<String>? = null

    private var recognizer: SpeechRecognizer? = null
    private var listening = false
    private var micOn = true
    private val logListener: () -> Unit = { ui.post { onLogEvent() } }
    private val speakingListener: (Boolean) -> Unit = { on -> ui.post { onSpeaking(on) } }

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        setContentView(R.layout.activity_main)
        window.addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON)
        Hub.init(this)
        PhoneBrain.init(this)

        tvLink = findViewById(R.id.tvLink)
        tvIssues = findViewById(R.id.tvIssues)
        tvStatus = findViewById(R.id.tvStatus)
        tvLog = findViewById(R.id.tvLog)
        tvServer = findViewById(R.id.tvServer)
        tvPartial = findViewById(R.id.tvPartial)
        swHandsFree = findViewById(R.id.swHandsFree)

        val prefs = getPreferences(MODE_PRIVATE)
        robotUrl = prefs.getString("robot", DEFAULT_ROBOT) ?: DEFAULT_ROBOT

        findViewById<Button>(R.id.btnStop).setOnClickListener { stopRobot() }
        findViewById<Button>(R.id.btnTalk).setOnClickListener { talkPressed() }
        findViewById<Button>(R.id.btnSettings).setOnClickListener { editRobotUrl() }
        findViewById<Button>(R.id.btnLog).setOnClickListener { startActivity(Intent(this, LogActivity::class.java)) }
        micOn = prefs.getBoolean("mic", true)
        swHandsFree.isChecked = micOn
        swHandsFree.setOnCheckedChangeListener { _, on ->
            micOn = on
            getPreferences(MODE_PRIVATE).edit().putBoolean("mic", on).apply()
            Hub.log("mode", if (on) "mic on: listening for “Hey Golem”" else "mic off")
            if (on) relisten(0) else { endSession("mic switched off"); stopListening() }
        }

        quietNotifications()
        Hub.listeners += logListener
        Hub.speakingListeners += speakingListener
        askPermissions()
        showLog()
        showServer()
    }

    override fun onResume() {
        super.onResume()
        ui.removeCallbacks(tick); ui.post(tick)
        if (micOn && checkSelfPermission(Manifest.permission.RECORD_AUDIO) == PackageManager.PERMISSION_GRANTED) relisten(800)
        polling = true
        thread(name = "poll", isDaemon = true) { pollLoop() }
    }

    override fun onPause() {
        polling = false
        super.onPause()
    }

    override fun onDestroy() {
        Hub.listeners -= logListener
        Hub.speakingListeners -= speakingListener
        recognizer?.destroy()
        super.onDestroy()
    }

    /**
     * Google's recognizer beeps on the notification stream (type 5) every time it starts and
     * every time it hears nothing, which while waiting for "Hey Golem" is every few seconds.
     * This phone's only job is the robot, so notification sounds go to zero; the robot's own
     * voice and tones are on the media stream and keep their volume.
     */
    private fun quietNotifications() {
        val am = getSystemService(AUDIO_SERVICE) as AudioManager
        val before = am.getStreamVolume(AudioManager.STREAM_NOTIFICATION)
        try {
            am.setStreamVolume(AudioManager.STREAM_NOTIFICATION, 0, 0)
            Hub.log("mode", "notification sounds off (recognizer beeps)", debug = true,
                detail = "notification volume $before -> ${am.getStreamVolume(AudioManager.STREAM_NOTIFICATION)}; media volume ${am.getStreamVolume(AudioManager.STREAM_MUSIC)}")
        } catch (e: SecurityException) {
            Hub.log("error", "could not silence the recognizer beeps: ${e.shortText()}",
                detail = "turn the notification volume down by hand (Settings > Sound)")
        }
    }

    // ---- permissions and the audio service ----

    private fun askPermissions() {
        val want = mutableListOf(Manifest.permission.RECORD_AUDIO)
        if (Build.VERSION.SDK_INT >= 33) want += Manifest.permission.POST_NOTIFICATIONS
        val missing = want.filter { checkSelfPermission(it) != PackageManager.PERMISSION_GRANTED }
        if (missing.isEmpty()) startAudioService() else requestPermissions(missing.toTypedArray(), REQ_PERMS)
    }

    override fun onRequestPermissionsResult(requestCode: Int, permissions: Array<out String>, grantResults: IntArray) {
        super.onRequestPermissionsResult(requestCode, permissions, grantResults)
        if (checkSelfPermission(Manifest.permission.RECORD_AUDIO) == PackageManager.PERMISSION_GRANTED) startAudioService()
        else Hub.log("error", "No microphone permission: voice is off")
    }

    private fun startAudioService() {
        val i = Intent(this, AudioService::class.java)
        if (Build.VERSION.SDK_INT >= 26) startForegroundService(i) else startService(i)
        ui.postDelayed({ showServer() }, 500)
    }

    // ---- polling the robot ----

    /** This phone's Wi-Fi address (the audio API's). */
    private fun phoneIp(): String? = try {
        NetworkInterface.getNetworkInterfaces().toList().filter { it.isUp && !it.isLoopback && it.name.startsWith("wlan") }
            .flatMap { it.inetAddresses.toList() }.filterIsInstance<Inet4Address>().firstOrNull()?.hostAddress
    } catch (_: Exception) { null }

    private fun pollLoop() {
        var helloAt = 0L
        while (polling) {
            val t0 = System.currentTimeMillis()
            if (t0 - helloAt > 10_000) {      // tell the voice agent (on the robot, behind /voice/) where this phone is
                helloAt = t0
                phoneIp()?.let { ip ->
                    try { RobotClient.post("$robotUrl/voice/hello", "{\"url\": \"http://$ip:${AudioService.PORT}\"}") } catch (_: Exception) {}
                }
            }
            val snap = RobotClient.fetch(robotUrl)
            Hub.latest = snap
            if (snap.reachable) PhoneBrain.robotLostAt = 0L
            else if (PhoneBrain.robotLostAt == 0L) PhoneBrain.robotLostAt = t0
            // The phone's own line to Claude: check it every minute (every 20 s while it is not working).
            if (PhoneBrain.hasKey() && t0 - PhoneBrain.checkedAt > (if (PhoneBrain.state == PhoneBrain.State.OK) 60_000 else 20_000))
                PhoneBrain.check()
            ui.post { show(snap) }
            Thread.sleep(maxOf(100L, POLL_MS - (System.currentTimeMillis() - t0)))
        }
    }

    private var wasReachable: Boolean? = null

    /** Who answers now: the robot's agent, else the phone's own Claude, else the keyword rules. */
    private fun brainLabel() = when {
        Hub.agentConnected() -> "robot (${Hub.agentName})"
        PhoneBrain.state == PhoneBrain.State.OK -> "phone's own Claude"
        PhoneBrain.hasKey() -> "phone's Claude: ${PhoneBrain.stateNote}"
        else -> "none (keywords only)"
    }

    private fun show(s: RobotSnapshot) {
        if (wasReachable != s.reachable) {
            Hub.log("link", if (s.reachable) "robot page reachable at $robotUrl" else "robot page unreachable at $robotUrl",
                detail = s.errors.entries.joinToString("\n") { "${it.key}: ${it.value}" })
            wasReachable = s.reachable
        }
        val issues = Diagnosis.issues(s)
        tvLink.text = (if (s.reachable) "● robot" else "● robot off?") + "  ·  brain: " + brainLabel()
        tvLink.setTextColor(Color.parseColor(when {
            s.reachable && Hub.agentConnected() -> "#66BB6A"
            PhoneBrain.state == PhoneBrain.State.OK || Hub.agentConnected() -> "#FFCA28"
            else -> "#EF5350"
        }))

        val worst = issues.maxOfOrNull { it.level } ?: Level.OK
        val msg = Hub.robotMessage
        if (!s.reachable) {      // the robot is off or away: say so calmly; the phone carries on by itself
            val mins = if (PhoneBrain.robotLostAt > 0) (System.currentTimeMillis() - PhoneBrain.robotLostAt) / 60_000 else 0
            tvIssues.text = "Robot not answering" + (if (mins > 0) " for $mins min" else "") + " (off or rebooting?).\n" +
                (if (PhoneBrain.state == PhoneBrain.State.OK) "Say “Hey Golem”: I'm on my own line to Claude."
                 else "My own line to Claude: ${PhoneBrain.stateNote}.")
            tvIssues.setBackgroundColor(Color.parseColor("#37474F"))
            tvStatus.text = Diagnosis.statusText(s)
            return
        }
        tvIssues.text = buildString {
            if (issues.isEmpty()) append("✓ All good") else issues.forEach { appendLine((if (it.level == Level.ERROR) "✖ " else "⚠ ") + it.text) }
            if (msg.isNotBlank()) append("\nRobot says: $msg")
        }.trim()
        tvIssues.setBackgroundColor(when (worst) {
            Level.OK -> Color.parseColor("#1B5E20"); Level.WARN -> Color.parseColor("#8D6E00"); Level.ERROR -> Color.parseColor("#8E1B1B")
        })
        tvStatus.text = Diagnosis.statusText(s)

        // Log problems as they come and go (shown on screen; spoken only when asked).
        // Log what changed, and say new problems once (not the ones already there at start-up).
        val keys = issues.map { it.key }.toSet()
        val before = lastIssueKeys
        for (i in issues.filter { before == null || it.key !in before }) {
            Hub.log("issue", i.text, detail = "level ${i.level}; rule key ${i.key}; shown, not spoken (ask “Hey Golem, what's wrong?”)")
        }
        before?.filter { it !in keys }?.forEach { Hub.log("cleared", it) }
        lastIssueKeys = keys
    }

    private fun stopRobot(turn: Long = Hub.newTurn().also { Hub.log("button", "STOP pressed", it) }) {
        val url = "$robotUrl/api/nav/stop"
        Hub.log("action", "POST $url {}", turn, detail = "the page's Stop: nav and aisle walker stop, zero /cmd_vel_direct")
        thread {
            val t0 = System.currentTimeMillis()
            val r = try {
                val body = RobotClient.stop(robotUrl)
                Hub.log("result", "OK in ${System.currentTimeMillis() - t0} ms", turn, detail = body.take(300))
                "Stopping."
            } catch (e: Exception) {
                Hub.log("error", "stop failed after ${System.currentTimeMillis() - t0} ms: ${e.shortText()}", turn)
                "I couldn't reach the robot to stop it!"
            }
            Hub.say(r, flush = true, turn = turn)
        }
    }

    private fun editRobotUrl() {
        val e = EditText(this).apply {
            setText(robotUrl); inputType = InputType.TYPE_TEXT_VARIATION_URI; setSingleLine()
        }
        AlertDialog.Builder(this)
            .setTitle("Robot page URL")
            .setMessage("Golem's page: $DEFAULT_ROBOT")
            .setView(e)
            .setPositiveButton("Save") { _, _ ->
                robotUrl = e.text.toString().trim().trimEnd('/').ifBlank { DEFAULT_ROBOT }
                getPreferences(MODE_PRIVATE).edit().putString("robot", robotUrl).apply()
            }
            .setNegativeButton("Cancel", null)
            .show()
    }

    // ---- voice ----

    private fun ensureRecognizer(): SpeechRecognizer? {
        if (recognizer != null) return recognizer
        if (!SpeechRecognizer.isRecognitionAvailable(this)) {
            Hub.log("error", "No speech recognizer on this phone (needs the Google app)")
            return null
        }
        recognizer = SpeechRecognizer.createSpeechRecognizer(this).apply { setRecognitionListener(listener) }
        return recognizer
    }

    // ---- voice: "Hey Golem" conversations ----
    //
    // The mic is always listening (unless switched off), but while no conversation is open
    // everything is ignored except "Hey Golem ..." (opens one) and a short "stop" (always
    // works). In a conversation every utterance goes to the agent (or, with no agent
    // connected, the keyword rules) until "Goodbye Golem" or SESSION_QUIET_MS with nobody
    // talking. Time spent waiting for the agent or speaking its answer does not count.

    private var session = false
    private var lastActivity = 0L
    private var awaitingTurn = 0L
    private var awaitingSince = 0L
    private var partial = ""
    private val tone by lazy { ToneGenerator(AudioManager.STREAM_MUSIC, 70) }
    private val tick = object : Runnable {
        override fun run() { sessionTick(); ui.postDelayed(this, 500) }
    }

    private fun touch() { lastActivity = System.currentTimeMillis() }

    private fun startSession(why: String) {
        session = true; touch()
        PhoneBrain.newConversation()
        Hub.log("session", "started: $why", detail = "every utterance now goes to ${brainLabel()}; " +
                "ends on “Goodbye Golem” or ${SESSION_QUIET_MS / 1000} s quiet")
        tone.startTone(ToneGenerator.TONE_PROP_ACK, 200)
        showVoiceState()
    }

    private fun endSession(why: String) {
        if (!session) return
        session = false
        awaitingTurn = 0
        Hub.log("session", "ended: $why")
        tone.startTone(ToneGenerator.TONE_PROP_PROMPT, 200)
        showVoiceState()
    }

    // Android's recognizer can hang with no callback at all: on 2026-12-05 it started at 16:51:44 and
    // never answered again (no results, no error), so it was never restarted and "Hey Golem" went
    // unheard for an hour until the mic switch was turned off and on. A working recognizer reports
    // the sound level many times a second; nothing from it for RECOGNIZER_HUNG_MS means start afresh.
    private var recognizerSign = 0L
    private val RECOGNIZER_HUNG_MS = 15_000L

    private fun sessionTick() {
        val now = System.currentTimeMillis()
        if (listening && now - recognizerSign > RECOGNIZER_HUNG_MS) {
            Hub.log("mic", "recognizer silent ${(now - recognizerSign) / 1000} s: starting it afresh")
            listening = false
            recognizer?.destroy(); recognizer = null
            recognizerSign = now
            relisten(300)
        }
        if (awaitingTurn != 0L && now - awaitingSince > 60_000) {
            Hub.log("error", "no answer from the agent in 60 s", awaitingTurn); awaitingTurn = 0
        }
        if (session) {
            if (awaitingTurn != 0L || Hub.isSpeaking()) touch()
            if (now - lastActivity > SESSION_QUIET_MS) endSession("${SESSION_QUIET_MS / 1000} s quiet")
        }
        showVoiceState()
    }

    private fun showVoiceState() {
        val state = when {
            awaitingTurn != 0L -> "🤖 thinking…"
            session -> "🎤 Listening… %d s".format(Locale.US, maxOf(0L, (SESSION_QUIET_MS - (System.currentTimeMillis() - lastActivity)) / 1000))
            !micOn -> "Mic off"
            else -> "Say “Hey Golem”"
        }
        tvPartial.text = if (partial.isBlank()) state else "$state\n“$partial”"
        tvPartial.setTextColor(Color.parseColor(if (session) "#66BB6A" else "#90CAF9"))
    }

    /** TALK: open a conversation without the wake phrase. */
    private fun talkPressed() {
        if (checkSelfPermission(Manifest.permission.RECORD_AUDIO) != PackageManager.PERMISSION_GRANTED) { askPermissions(); return }
        if (session) endSession("TALK pressed again") else { startSession("TALK pressed"); startListening() }
    }

    private fun startListening() {
        if (Hub.isSpeaking() || AudioService.micBusy || listening) return
        val r = ensureRecognizer() ?: return
        val i = Intent(RecognizerIntent.ACTION_RECOGNIZE_SPEECH).apply {
            putExtra(RecognizerIntent.EXTRA_LANGUAGE_MODEL, RecognizerIntent.LANGUAGE_MODEL_FREE_FORM)
            putExtra(RecognizerIntent.EXTRA_LANGUAGE, "en-US")
            putExtra(RecognizerIntent.EXTRA_PARTIAL_RESULTS, true)
            putExtra(RecognizerIntent.EXTRA_MAX_RESULTS, 3)
            putExtra(RecognizerIntent.EXTRA_CALLING_PACKAGE, packageName)
        }
        listening = true
        recognizerSign = System.currentTimeMillis()
        Hub.log("mic", "recognizer started (${if (session) "conversation" else "waiting for Hey Golem"})", debug = true)
        r.startListening(i)
    }

    private fun stopListening() {
        listening = false
        recognizer?.cancel()
        partial = ""
        showVoiceState()
    }

    private fun relisten(delay: Long = 300) {
        ui.postDelayed({ if ((micOn || session) && !listening) startListening() }, delay)
    }

    private fun onSpeaking(on: Boolean) {
        if (on && listening) { recognizer?.cancel(); listening = false }
        if (!on) { touch(); relisten(500) }
    }

    private val listener = object : RecognitionListener {
        override fun onReadyForSpeech(params: Bundle?) { recognizerSign = System.currentTimeMillis() }
        override fun onBeginningOfSpeech() { recognizerSign = System.currentTimeMillis(); if (session) touch(); Hub.log("mic", "speech began", debug = true) }
        override fun onRmsChanged(rmsdB: Float) { recognizerSign = System.currentTimeMillis() }
        override fun onBufferReceived(buffer: ByteArray?) {}
        override fun onEndOfSpeech() { recognizerSign = System.currentTimeMillis(); Hub.log("mic", "speech ended, recognising", debug = true) }
        override fun onEvent(eventType: Int, params: Bundle?) {}

        override fun onPartialResults(p: Bundle?) {
            p?.getStringArrayList(SpeechRecognizer.RESULTS_RECOGNITION)?.firstOrNull()?.let {
                // Outside a conversation, show nothing unless it is the wake phrase starting
                if (!session && !Commands.wake(it).first) return
                partial = it; if (session) touch(); showVoiceState()
            }
        }

        override fun onResults(results: Bundle?) {
            listening = false
            partial = ""
            val alts = results?.getStringArrayList(SpeechRecognizer.RESULTS_RECOGNITION) ?: arrayListOf()
            val conf = results?.getFloatArray(SpeechRecognizer.CONFIDENCE_SCORES)
            val text = alts.firstOrNull()
            if (!text.isNullOrBlank()) heard(text, alts.mapIndexed { i, a -> a to conf?.getOrNull(i) })
            showVoiceState()
            relisten()
        }

        override fun onError(error: Int) {
            listening = false
            partial = ""
            Hub.log("mic", "recognizer: ${errorName(error)}", debug = true)
            when (error) {
                SpeechRecognizer.ERROR_NO_MATCH, SpeechRecognizer.ERROR_SPEECH_TIMEOUT, SpeechRecognizer.ERROR_CLIENT -> {}
                SpeechRecognizer.ERROR_INSUFFICIENT_PERMISSIONS -> Hub.log("error", "speech: no microphone permission")
                SpeechRecognizer.ERROR_NETWORK, SpeechRecognizer.ERROR_NETWORK_TIMEOUT -> Hub.log("error", "speech: no network for the recognizer")
                SpeechRecognizer.ERROR_RECOGNIZER_BUSY -> { recognizer?.destroy(); recognizer = null }
                else -> Hub.log("error", "speech: ${errorName(error)}")
            }
            showVoiceState()
            relisten(if (error == SpeechRecognizer.ERROR_NO_MATCH || error == SpeechRecognizer.ERROR_SPEECH_TIMEOUT) 200 else 1500)
        }
    }

    private fun logHeard(text: String, turn: Long, alts: List<Pair<String, Float?>>, debug: Boolean) =
        Hub.log("heard", "“$text”", turn, source = "mic", debug = debug, detail = buildString {
            append(if (session) "in a conversation" else "no conversation open")
            alts.forEachIndexed { i, (a, c) ->
                append("\n  ${i + 1}. “$a”"); if (c != null && c >= 0) append("  confidence %.2f".format(Locale.US, c))
            }
        })

    /**
     * One utterance, as a turn in the log: heard -> decide -> handoff to the agent (or the
     * keyword rules: parse -> action -> said). The agent and the web page read the same
     * lines from GET /heard on the phone.
     */
    private fun heard(text: String, alts: List<Pair<String, Float?>>) {
        val turn = Hub.newTurn()
        val (woke, afterWake) = Commands.wake(text)
        if (Commands.isStop(text)) {
            logHeard(text, turn, alts, debug = false)
            Hub.log("decide", "STOP → stop the robot now (works any time)", turn)
            if (session) touch()
            stopRobot(turn)
            return
        }
        if (!session) {
            if (!woke) {
                logHeard(text, turn, alts, debug = true)
                Hub.log("decide", "ignored: no “Hey Golem” and no conversation open", turn, debug = true)
                return
            }
            logHeard(text, turn, alts, debug = false)
            startSession("“Hey Golem”")
            if (afterWake.isBlank()) { Hub.log("decide", "woken; waiting for the request", turn); return }
            request(afterWake, turn)
            return
        }
        logHeard(text, turn, alts, debug = false)
        touch()
        if (Commands.goodbye(text)) {
            Hub.log("decide", "goodbye → end the conversation", turn)
            Hub.say("Goodbye.", turn = turn)
            endSession("“Goodbye Golem”")
            return
        }
        if (woke && afterWake.isBlank()) { Hub.log("decide", "“Hey Golem” again: still listening", turn); return }
        request(if (woke) afterWake else text, turn)
    }

    /** A request inside a conversation: to the agent if one is polling, else the keyword rules. */
    private fun request(text: String, turn: Long) {
        if (Hub.agentConnected()) {
            Hub.log("decide", "→ agent “${Hub.agentName}”", turn)
            Hub.log("handoff", text, turn, detail = "for the agent: answer with POST /trace, turn $turn")
            awaitingTurn = turn; awaitingSince = System.currentTimeMillis()
            showVoiceState()
            return
        }
        if (PhoneBrain.ready()) {
            Hub.log("decide", "→ the phone's own Claude (the robot's brain is not connected)", turn,
                detail = "robot's page ${if (Hub.latest?.reachable == true) "answering" else "not answering"}; phone line: ${PhoneBrain.stateNote}")
            awaitingTurn = turn; awaitingSince = System.currentTimeMillis()
            showVoiceState()
            val url = robotUrl
            thread(name = "phone-brain") {
                val reply = try { PhoneBrain.answer(turn, text, url) } catch (e: Exception) {
                    Hub.log("error", "phone brain: ${e.javaClass.simpleName}: ${e.shortText()}", turn); "Something went wrong in my head."
                }
                Hub.say(reply, turn = turn, source = "phone-claude")
            }
            return
        }
        val p = Commands.parse(text)
        Hub.log("parse", "no brain connected: keyword rules · command ${p.command}" + (p.keyword?.let { " (matched “$it”)" } ?: ""), turn,
            detail = "normalised “${p.normalized}”. Rules, first match wins:\n" +
                Commands.RULES.joinToString("\n") { (c, w) -> "  $c ← ${w.joinToString(", ")}" })
        val s = Hub.latest
        when (p.command) {
            Command.STOP -> stopRobot(turn)
            Command.HELP -> Hub.say(Diagnosis.spokenProblems(s), turn = turn)
            Command.STATUS -> Hub.say(Diagnosis.spokenStatus(s), turn = turn)
            Command.BATTERY -> Hub.say(Diagnosis.spokenBattery(s), turn = turn)
            Command.WHERE -> Hub.say(Diagnosis.spokenWhere(s), turn = turn)
            Command.WHAT_CAN_I_SAY -> Hub.say(Commands.HINT, turn = turn)
            Command.NONE -> Hub.say("Neither the robot's brain nor my own line to Claude is working, so I only know: stop, help me, status, battery, and where are you.", turn = turn)
        }
    }

    private fun errorName(e: Int) = when (e) {
        SpeechRecognizer.ERROR_NO_MATCH -> "no match"
        SpeechRecognizer.ERROR_SPEECH_TIMEOUT -> "no speech (timeout)"
        SpeechRecognizer.ERROR_NETWORK -> "network error"
        SpeechRecognizer.ERROR_NETWORK_TIMEOUT -> "network timeout"
        SpeechRecognizer.ERROR_AUDIO -> "audio error"
        SpeechRecognizer.ERROR_CLIENT -> "client error (cancelled)"
        SpeechRecognizer.ERROR_RECOGNIZER_BUSY -> "recognizer busy"
        SpeechRecognizer.ERROR_INSUFFICIENT_PERMISSIONS -> "no mic permission"
        SpeechRecognizer.ERROR_SERVER -> "server error"
        else -> "error $e"
    }

    // ---- display ----

    private fun onLogEvent() {
        val e = Hub.events.lastOrNull()
        if (e != null && awaitingTurn != 0L && e.turn == awaitingTurn && (e.kind == "said" || e.kind == "error")) {
            awaitingTurn = 0; touch(); showVoiceState()
        }
        showLog()
    }

    private fun showLog() {
        val fmt = SimpleDateFormat("HH:mm:ss", Locale.US)
        tvLog.text = Hub.events.filter { !it.debug }.takeLast(12).reversed().joinToString("\n") {
            "${fmt.format(Date(it.t))}  ${it.kind.padEnd(6)} ${it.text}"
        }.ifEmpty { "Say “Hey Golem”, then what you need. “Goodbye Golem” ends the conversation." }
    }

    private fun showServer() {
        val ip = try {
            NetworkInterface.getNetworkInterfaces().toList().filter { it.isUp && !it.isLoopback }
                .flatMap { it.inetAddresses.toList() }.filterIsInstance<Inet4Address>().map { it.hostAddress }
        } catch (_: Exception) { emptyList() }
        tvServer.text = "robot: $robotUrl\nphone audio API: " +
                (if (AudioService.running) "" else "(starting) ") +
                ip.joinToString(", ") { "http://$it:${AudioService.PORT}/" }.ifEmpty { "port ${AudioService.PORT}" }
    }
}
