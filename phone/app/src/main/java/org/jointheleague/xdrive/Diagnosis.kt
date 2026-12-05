package org.jointheleague.xdrive

import org.json.JSONObject
import java.util.Locale

enum class Level { OK, WARN, ERROR }

/** [text] is shown, [spoken] is said aloud. */
data class Issue(val level: Level, val key: String, val text: String, val spoken: String = text)

/**
 * Turns a poll of the robot into a list of problems and a status read-out.
 * Thresholds follow the robot's own code: xdrive_base refuses to drive below
 * 10400 mV (--battery-stop-mv).
 */
object Diagnosis {
    const val BATTERY_STOP_MV = 10400
    const val BATTERY_WARN_MV = 11000
    private const val SENSOR_STALE_S = 3.0
    private const val DRIVE_STALE_S = 5.0

    fun issues(s: RobotSnapshot?): List<Issue> {
        if (s == null) return emptyList()
        if (!s.reachable) return listOf(Issue(Level.ERROR, "link", "Can't reach the robot's page",
            "I can't reach the robot. Is it on, and is the phone on the robot's Wi-Fi?"))
        val out = mutableListOf<Issue>()

        val d = s.drive
        if (d == null) out += Issue(Level.ERROR, "drive", "No drive status (thor): ${s.errors["drive"]}",
            "I have no drive status from thor.")
        else {
            if ((s.driveAgeS ?: 0.0) > DRIVE_STALE_S)
                out += Issue(Level.ERROR, "drive_stale", "Drive status is ${s.driveAgeS!!.toInt()} s old: xdrive_base stopped?",
                    "The drive controller stopped reporting.")
            val mv = d.optInt("battery_mv", 0)
            when {
                mv in 1 until BATTERY_STOP_MV -> out += Issue(Level.ERROR, "battery",
                    "Battery %.2f V: below the stop level, it won't drive".format(Locale.US, mv / 1000.0),
                    "My battery is flat, %.1f volts. Please charge me.".format(Locale.US, mv / 1000.0))
                mv in BATTERY_STOP_MV until BATTERY_WARN_MV -> out += Issue(Level.WARN, "battery",
                    "Battery %.2f V: getting low".format(Locale.US, mv / 1000.0),
                    "My battery is getting low, %.1f volts.".format(Locale.US, mv / 1000.0))
            }
            val note = d.optString("note")
            if (note.isNotBlank() && note != "null") out += Issue(Level.WARN, "note:$note", "Drive: $note", "Drive says: $note.")
            d.optJSONObject("lift")?.let {
                if (it.optBoolean("in_hand")) out += Issue(Level.WARN, "in_hand", "Picked up: wheels off", "I've been picked up.")
            }
            d.optJSONObject("imu")?.let {
                val tilt = it.optDouble("hub_tilt_deg", 0.0)
                if (tilt > 10) out += Issue(Level.WARN, "tilt", "Tilted %.0f°".format(Locale.US, tilt), "I'm tilted.")
            }
            d.optJSONObject("unstuck")?.let {
                val now = it.optString("now")
                if (now.isNotBlank() && now != "null") out += Issue(Level.WARN, "unstuck", "Getting unstuck ($now)", "I'm stuck and trying to get free.")
            }
            d.optJSONObject("traction")?.let {
                if (it.optBoolean("gave_up")) out += Issue(Level.WARN, "traction", "Traction search gave up", "I lost traction and gave up.")
            }
            val worst = d.optDouble("worst_tick_ms", 0.0)
            if (worst > 150) out += Issue(Level.WARN, "slow", "Control loop slow: worst tick %.0f ms".format(Locale.US, worst), "My control loop is running slow.")
        }

        val st = s.state
        if (st == null) out += Issue(Level.ERROR, "api", "No sensor API (vidar): ${s.errors["state"]}", "I can't reach the sensor computer, vidar.")
        else st.optJSONObject("age")?.let { age ->
            for ((name, said) in listOf("scan" to "lidar", "color" to "colour camera", "depth" to "depth camera")) {
                if (age.isNull(name)) out += Issue(Level.ERROR, "age:$name", "No $said data yet", "I have no $said data.")
                else {
                    val a = age.optDouble(name)
                    if (a > SENSOR_STALE_S) out += Issue(Level.ERROR, "age:$name", "$said silent for ${a.toInt()} s", "My $said stopped.")
                }
            }
        }

        s.nav?.let { n ->
            val note = n.optString("note")
            val state = n.optString("state")
            if (state.contains("stuck") || state.contains("blocked") || note.contains("blocked"))
                out += Issue(Level.WARN, "nav", "Nav: $state $note".trim(), "Navigation says: $state, $note.")
        }
        return out
    }

    fun statusText(s: RobotSnapshot?): String {
        if (s == null) return ""
        val b = StringBuilder()
        s.drive?.let { d ->
            b.appendLine("drive    ${d.optString("state")}  ${d.optString("note")}")
            val mv = d.optInt("battery_mv", 0)
            b.appendLine("battery  " + if (mv > 0) "%.2f V".format(Locale.US, mv / 1000.0) else "?")
            b.appendLine("odom     x %.2f  y %.2f  yaw %.0f°".format(Locale.US, d.optDouble("x"), d.optDouble("y"), d.optDouble("yaw_deg")))
            d.optJSONArray("vel")?.let { b.appendLine("vel      $it") }
            b.appendLine("guard    ${d.opt("guard")}   worst tick ${d.opt("worst_tick_ms")} ms")
            s.driveAgeS?.let { b.appendLine("status   %.0f s old".format(Locale.US, it)) }
        } ?: b.appendLine("drive    — ${s.errors["drive"] ?: ""}")
        s.nav?.let { n ->
            b.appendLine("nav      ${n.optString("state")}  ${n.optString("note")}")
            n.optJSONArray("pose")?.let {
                b.appendLine("shop     x %.2f  y %.2f  θ %.0f°".format(Locale.US, it.optDouble(0), it.optDouble(1), Math.toDegrees(it.optDouble(2))))
            }
            if (!n.isNull("goal")) b.appendLine("goal     ${n.opt("goal")}")
        } ?: b.appendLine("nav      — ${s.errors["nav"] ?: ""}")
        s.state?.let { st ->
            st.optJSONObject("age")?.let { a ->
                b.appendLine("ages     " + listOf("scan", "color", "depth", "map").joinToString("  ") {
                    "$it " + if (a.isNull(it)) "—" else "%.1f".format(Locale.US, a.optDouble(it))
                })
            }
            b.appendLine("tilt     ${st.opt("chassis_tilt_deg")}°   map epoch ${st.opt("map_epoch")}")
        } ?: b.appendLine("sensors  — ${s.errors["state"] ?: ""}")
        return b.toString().trimEnd()
    }

    /** "Help me" / "what's wrong" */
    fun spokenProblems(s: RobotSnapshot?): String {
        if (s == null) return "I haven't heard from the robot yet."
        val iss = issues(s)
        if (iss.isEmpty()) return "Nothing's wrong that I can see. " + spokenBattery(s)
        return iss.joinToString(" ") { it.spoken }
    }

    /** "Status" / "how are you" */
    fun spokenStatus(s: RobotSnapshot?): String {
        if (s == null || !s.reachable) return "I can't reach the robot."
        val parts = mutableListOf<String>()
        s.drive?.let { parts += "Drive is ${it.optString("state").ifBlank { "unknown" }}." }
        s.nav?.let { n ->
            val st = n.optString("state")
            if (st.isNotBlank()) parts += "Navigation is $st."
        }
        parts += spokenBattery(s)
        val n = issues(s).size
        parts += if (n == 0) "No problems." else "$n ${if (n == 1) "problem" else "problems"}. Say help me to hear them."
        return parts.joinToString(" ")
    }

    fun spokenBattery(s: RobotSnapshot?): String {
        val mv = s?.drive?.optInt("battery_mv", 0) ?: 0
        return if (mv > 0) "Battery is %.1f volts.".format(Locale.US, mv / 1000.0) else "I don't know the battery voltage."
    }

    fun spokenWhere(s: RobotSnapshot?): String {
        val p = s?.nav?.optJSONArray("pose") ?: return "I don't know where I am in the shop."
        return "I'm at x %.1f, y %.1f metres in the shop.".format(Locale.US, p.optDouble(0), p.optDouble(1))
    }
}
