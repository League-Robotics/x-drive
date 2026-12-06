package org.jointheleague.xdrive

import android.content.Context
import android.content.Intent
import android.content.IntentFilter
import android.net.wifi.WifiManager
import android.os.BatteryManager
import com.anthropic.client.AnthropicClient
import com.anthropic.client.okhttp.AnthropicOkHttpClient
import com.anthropic.core.JsonValue
import com.anthropic.errors.AnthropicIoException
import com.anthropic.errors.AnthropicServiceException
import com.anthropic.errors.PermissionDeniedException
import com.anthropic.errors.RateLimitException
import com.anthropic.errors.UnauthorizedException
import com.anthropic.models.messages.ContentBlockParam
import com.anthropic.models.messages.MessageCreateParams
import com.anthropic.models.messages.MessageParam
import com.anthropic.models.messages.OutputConfig
import com.anthropic.models.messages.ThinkingConfigAdaptive
import com.anthropic.models.messages.Tool
import com.anthropic.models.messages.ToolResultBlockParam
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale

/**
 * The phone's own line to Claude, with its own key, over the phone's own Wi-Fi.
 *
 * The robot's voice agent (pis/voice_agent/agent.py on heimdall) is the main brain: it can drive.
 * When it is not there (the robot is off, rebooting, or heimdall is down), the phone answers
 * by itself with this: it knows what the phone can see (is the robot's page answering, is the
 * robot's agent connected, the phone's battery and Wi-Fi) and can say so, read the robot's status
 * if the page answers, and stop the robot. It cannot drive.
 *
 * The key is put on the phone by adb, never in the APK (SetKeyReceiver); it is kept in the app's
 * private preferences.
 */
object PhoneBrain {
    const val MODEL = "claude-opus-5-5"
    private const val PREFS = "brain"

    enum class State { NO_KEY, UNKNOWN, OK, NO_INTERNET, KEY_REJECTED, ERROR }

    @Volatile var state = State.NO_KEY; private set
    @Volatile var stateNote = "no key"; private set
    @Volatile var checkedAt = 0L; private set
    @Volatile var robotLostAt = 0L          // when the robot's page stopped answering (0 = answering)

    private lateinit var app: Context
    private var client: AnthropicClient? = null
    private val history = mutableListOf<MessageParam>()
    private var lastTurnAt = 0L

    private val SYSTEM = """You are Golem, the League's X-drive robot, speaking through the Android phone mounted on
the robot. This is the phone's own connection to you: the robot's main brain (an agent on heimdall, one of the
robot's Raspberry Pis, that can drive) is not connected right now, so the phone is answering on its own. The phone
has its own battery and Wi-Fi (Robot_Garage), so it keeps working when the robot is switched off.

Each message starts with [phone's view: ...]: what the phone can see right now. Use it. If the robot's web page
(Golem, 192.168.4.100) is not answering, the robot is most likely switched off, rebooting, or its Wi-Fi is down;
say so plainly, once, and don't nag. If the page answers but the robot's brain is not connected, the robot is on
but its voice agent (xdrive-voice on heimdall) is not running yet; it usually comes back within a minute of boot.

You can read the robot's status (get_robot_status) and stop it (stop_robot) when its page answers. You cannot
drive: if asked, say driving needs the robot's brain, and suggest waiting for it or checking the robot is on.

Speak for the ear: one or two short sentences, no lists or markdown, numbers rounded. Speech recognition makes
mistakes; take the likely meaning."""

    private fun schema(props: Map<String, Any> = emptyMap(), required: List<String> = emptyList()) =
        Tool.InputSchema.builder()
            .properties(Tool.InputSchema.Properties.builder().apply {
                props.forEach { (k, v) -> putAdditionalProperty(k, JsonValue.from(v)) }
            }.build())
            .required(required)
            .build()

    private val TOOLS = listOf(
        Tool.builder().name("get_robot_status")
            .description("Ask the robot's web page now: drive state, battery, pose, sensors, problems. Fails if the robot is off.")
            .inputSchema(schema()).build(),
        Tool.builder().name("stop_robot")
            .description("Stop the robot's navigation and any move. Use when asked to stop.")
            .inputSchema(schema()).build(),
    )

    fun init(ctx: Context) {
        app = ctx.applicationContext
        val key = app.getSharedPreferences(PREFS, Context.MODE_PRIVATE).getString("key", null)
        setKey(key, save = false)
    }

    fun setKey(key: String?, save: Boolean = true) {
        if (save) app.getSharedPreferences(PREFS, Context.MODE_PRIVATE).edit().putString("key", key).apply()
        client = if (key.isNullOrBlank()) null else AnthropicOkHttpClient.builder().apiKey(key).build()
        state = if (client == null) State.NO_KEY else State.UNKNOWN
        stateNote = if (client == null) "no key" else "key set, not checked yet"
        synchronized(history) { history.clear() }
    }

    fun hasKey() = client != null
    fun ready() = client != null && state != State.KEY_REJECTED

    /** Is the key good and the API reachable? Cheap: looks up the model, no tokens. Blocking. */
    fun check(): State {
        val c = client ?: return State.NO_KEY.also { state = it }
        val before = state
        try {
            c.models().retrieve(MODEL)
            state = State.OK; stateNote = "Claude reachable, key accepted"
        } catch (e: UnauthorizedException) {
            state = State.KEY_REJECTED; stateNote = "key rejected (401)"
        } catch (e: PermissionDeniedException) {
            state = State.KEY_REJECTED; stateNote = "key not allowed (403)"
        } catch (e: AnthropicServiceException) {
            state = State.ERROR; stateNote = "API error ${e.statusCode()}"
        } catch (e: AnthropicIoException) {
            state = State.NO_INTERNET; stateNote = "can't reach api.anthropic.com: ${e.message?.take(60)}"
        } catch (e: Exception) {
            state = State.ERROR; stateNote = "${e.javaClass.simpleName}: ${e.message?.take(60)}"
        }
        checkedAt = System.currentTimeMillis()
        if (state != before) Hub.log("brain", "phone's Claude line: $stateNote")
        return state
    }

    fun newConversation() = synchronized(history) { history.clear() }

    /** What the phone can see, at the head of every message. */
    private fun phoneView(): String {
        val s = Hub.latest
        val now = System.currentTimeMillis()
        val robot = when {
            s == null -> "not polled yet"
            s.reachable -> "answering"
            robotLostAt > 0 -> "NOT answering for ${(now - robotLostAt) / 1000} s (${s.errors.values.firstOrNull() ?: "no reply"})"
            else -> "NOT answering (${s.errors.values.firstOrNull() ?: "no reply"})"
        }
        val agent = if (Hub.agentConnected()) "connected" else
            if (Hub.agentPollAt > 0) "not connected (last seen ${(now - Hub.agentPollAt) / 1000} s ago)" else "not connected since the app started"
        val bat = app.registerReceiver(null, IntentFilter(Intent.ACTION_BATTERY_CHANGED))
        val pct = bat?.let { it.getIntExtra(BatteryManager.EXTRA_LEVEL, -1) * 100 / maxOf(1, it.getIntExtra(BatteryManager.EXTRA_SCALE, 100)) }
        val charging = (bat?.getIntExtra(BatteryManager.EXTRA_PLUGGED, 0) ?: 0) != 0
        @Suppress("DEPRECATION")
        val ssid = try { (app.getSystemService(Context.WIFI_SERVICE) as WifiManager).connectionInfo?.ssid?.trim('"') } catch (_: Exception) { null }
        val issues = Diagnosis.issues(s).joinToString("; ") { it.text }.ifEmpty { "none" }
        return "[phone's view: time ${SimpleDateFormat("HH:mm", Locale.US).format(Date(now))}; robot's page $robot; " +
                "robot's brain $agent; robot problems seen by the phone: $issues; phone battery ${pct ?: "?"}%" +
                (if (charging) " charging" else "") + "; phone Wi-Fi ${ssid ?: "?"}]"
    }

    private fun runTool(name: String, robotUrl: String): String = when (name) {
        "get_robot_status" -> {
            val s = RobotClient.fetch(robotUrl)
            Hub.latest = s
            if (!s.reachable) "the robot's page is not answering: ${s.errors}"
            else Diagnosis.statusText(s) + "\nproblems: " + Diagnosis.issues(s).joinToString("; ") { it.text }.ifEmpty { "none" }
        }
        "stop_robot" -> RobotClient.stop(robotUrl).take(300)
        else -> throw IllegalArgumentException("unknown tool $name")
    }

    /** One utterance; returns what to say. Blocking (call off the main thread). Logs every step. */
    fun answer(turn: Long, text: String, robotUrl: String): String {
        val c = client ?: return "I have no key for my own line to Claude."
        val src = "phone-claude"
        val now = System.currentTimeMillis()
        synchronized(history) {
            if (now - lastTurnAt > 10 * 60_000) history.clear()
            lastTurnAt = now
            history += MessageParam.ofUser("${phoneView()}\n$text")
        }
        var reply: String? = null
        for (step in 1..5) {
            val t0 = System.currentTimeMillis()
            val params = MessageCreateParams.builder()
                .model(MODEL)
                .maxTokens(3000L)
                .system(SYSTEM)
                .thinking(ThinkingConfigAdaptive.builder().display(ThinkingConfigAdaptive.Display.SUMMARIZED).build())
                .outputConfig(OutputConfig.builder().effort(OutputConfig.Effort.LOW).build())
                .tools(TOOLS.map { com.anthropic.models.messages.ToolUnion.ofTool(it) })
                .messages(synchronized(history) { history.toList() })
                .build()
            val resp = try {
                c.messages().create(params)
            } catch (e: UnauthorizedException) {
                state = State.KEY_REJECTED; stateNote = "key rejected (401)"
                return fail(turn, "phone's key rejected (401)", "My own key to Claude was rejected.")
            } catch (e: RateLimitException) {
                return fail(turn, "rate limited", "I'm being rate limited. Try again in a minute.")
            } catch (e: AnthropicServiceException) {
                return fail(turn, "API error ${e.statusCode()}: ${e.message?.take(100)}", "Claude returned an error.")
            } catch (e: AnthropicIoException) {
                state = State.NO_INTERNET; stateNote = "can't reach api.anthropic.com"
                return fail(turn, "no internet: ${e.message?.take(80)}", "I can't reach Claude: the phone has no internet.")
            }
            state = State.OK; stateNote = "Claude reachable, key accepted"; checkedAt = System.currentTimeMillis()
            synchronized(history) { history += resp.toParam() }     // unchanged, thinking included
            val u = resp.usage()
            Hub.log("llm", "phone call $step: ${(System.currentTimeMillis() - t0) / 100 / 10.0} s, stop ${resp.stopReason().orElse(null)}",
                turn, source = src, detail = "$MODEL, effort low; input ${u.inputTokens()}, output ${u.outputTokens()} tokens")
            val results = mutableListOf<ContentBlockParam>()
            val said = mutableListOf<String>()
            for (b in resp.content()) {
                b.thinking().ifPresent { t -> if (t.thinking().isNotBlank()) Hub.log("think", t.thinking().trim(), turn, source = src) }
                b.text().ifPresent { t -> if (t.text().isNotBlank()) said += t.text().trim() }
                b.toolUse().ifPresent { tu ->
                    Hub.log("tool", "${tu.name()}()", turn, source = src)
                    val out = try {
                        runTool(tu.name(), robotUrl).also { Hub.log("result", "${tu.name()}: ok", turn, source = src, detail = it.take(1500)) }
                    } catch (e: Exception) {
                        "error: ${e.shortText()}".also { Hub.log("error", "${tu.name()}: ${e.shortText()}", turn, source = src) }
                    }
                    results += ContentBlockParam.ofToolResult(ToolResultBlockParam.builder().toolUseId(tu.id()).content(out).build())
                }
            }
            if (said.isNotEmpty()) reply = said.last()
            val stop = resp.stopReason().map { it.toString() }.orElse("")
            if (stop == "refusal") return fail(turn, "refused", "I can't help with that one.")
            if (results.isNotEmpty()) {
                synchronized(history) { history += MessageParam.ofUserOfContentBlockParams(results) }
                continue
            }
            break
        }
        return reply ?: "Okay."
    }

    private fun fail(turn: Long, why: String, spoken: String): String {
        Hub.log("error", why, turn, source = "phone-claude")
        synchronized(history) { history.clear() }
        return spoken
    }
}
