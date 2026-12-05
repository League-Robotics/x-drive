package org.jointheleague.xdrive

import java.util.Locale

enum class Command { STOP, HELP, STATUS, BATTERY, WHERE, WHAT_CAN_I_SAY, NONE }

/**
 * Words to commands. Only STOP moves the robot (it stops it); nothing here
 * starts it moving.
 *
 * In hands-free mode an utterance must name the robot ("robot", "golem",
 * "x drive", "hey ...") to count, except "stop", which always counts.
 */
object Commands {
    private val WAKE = listOf("hey robot", "ok robot", "robot", "golem", "x drive", "xdrive", "hey")

    /** [wake]: the wake word found, if any; [keyword]: the word that picked [command]. */
    data class Parsed(val command: Command, val addressed: Boolean, val rest: String,
                      val wake: String? = null, val keyword: String? = null, val normalized: String = "")

    fun parse(raw: String): Parsed {
        var t = raw.lowercase(Locale.US).replace(Regex("[^a-z0-9' ]"), " ").replace(Regex("\\s+"), " ").trim()
        val normalized = t
        var wake: String? = null
        for (w in WAKE) {
            if (t.startsWith("$w ") || t == w) { wake = w; t = t.removePrefix(w).trim(); break }
        }
        if (wake == null) wake = WAKE.firstOrNull { Regex("\\b$it\\b").containsMatchIn(t) }
        val (cmd, kw) = match(t)
        return Parsed(cmd, wake != null, t, wake, kw, normalized)
    }

    /** In order: the first rule with a word in the text wins. */
    val RULES: List<Pair<Command, List<String>>> = listOf(
        Command.STOP to listOf("stop", "halt", "freeze", "whoa", "abort"),
        Command.HELP to listOf("help me", "what's wrong", "whats wrong", "what is wrong", "problem", "problems", "issues", "trouble"),
        Command.WHAT_CAN_I_SAY to listOf("what can i say", "commands"),
        Command.BATTERY to listOf("battery", "voltage", "charge"),
        Command.WHERE to listOf("where are you", "where am i", "position", "location"),
        Command.STATUS to listOf("status", "how are you", "report", "how's it going", "hows it going"),
        Command.HELP to listOf("help"),
    )

    private fun match(t: String): Pair<Command, String?> {
        for ((cmd, words) in RULES)
            words.firstOrNull { Regex("\\b$it\\b").containsMatchIn(t) }?.let { return cmd to it }
        return Command.NONE to null
    }

    // "Hey Golem" as the recognizer tends to write it: golem, gollum, golum, goal em, go lem, goalie
    private const val NAME = "(golem|gollum|golum|goal ?em|go ?lem|goleman|goalie|gol[ae]m)"
    // Only at the start of what was said ("um, hey golem ..." allowed): "... waiting for hey golem ..." in
    // the middle of a sentence is talk about the robot, not to it.
    private val WAKE_RE = Regex("^((um|uh|so|ok|okay|oh|and)\\s+)?(hey|hi|hay|a|yo|hello|ok|okay)\\s+$NAME\\b")
    private val BYE_RE = Regex("\\b(good ?bye|bye|bye bye|goodnight|good night|thanks|thank you|that's all|see you)\\s*,?\\s*$NAME\\b")

    private fun norm(raw: String) = raw.lowercase(Locale.US).replace(Regex("[^a-z0-9' ]"), " ").replace(Regex("\\s+"), " ").trim()

    /** "Hey Golem, what's the battery?" -> (true, "what's the battery"); no wake phrase -> (false, ""). */
    fun wake(raw: String): Pair<Boolean, String> {
        val t = norm(raw)
        val m = WAKE_RE.find(t) ?: return false to ""
        return true to t.substring(m.range.last + 1).trim()
    }

    fun goodbye(raw: String): Boolean = BYE_RE.containsMatchIn(norm(raw))

    /** A short utterance that is mainly "stop": acted on at any time, session or not. */
    fun isStop(raw: String): Boolean {
        val t = norm(raw)
        return t.split(' ').size <= 4 && Regex("\\b(stop|halt|freeze|whoa)\\b").containsMatchIn(t)
    }

    const val HINT = "You can say: stop, help me, status, battery, or where are you."
}
