package org.jointheleague.xdrive

import org.json.JSONObject
import java.net.HttpURLConnection
import java.net.URL

/**
 * One poll of the robot's web page (Golem, http://192.168.4.100 by default):
 *
 *   /drive/status.json  thor's xdrive_base status file (state, note, battery, IMU check, lift, unstuck)
 *   /api/state          vidar's sensor API: age of colour, depth, scan and map inputs, chassis tilt
 *   /api/nav            vidar's navigator: state, note, pose in the shop, goal
 *
 * Each part can fail on its own; the page is "unreachable" only when all three do.
 */
data class RobotSnapshot(
    val drive: JSONObject?,
    val driveAgeS: Double?,       // how old status.json is (nginx Last-Modified vs Date)
    val state: JSONObject?,
    val nav: JSONObject?,
    val errors: Map<String, String>,
    val fetchedAt: Long = System.currentTimeMillis(),
) {
    val reachable get() = drive != null || state != null || nav != null
}

object RobotClient {
    private const val TIMEOUT_MS = 2500

    fun fetch(base: String): RobotSnapshot {
        val errors = mutableMapOf<String, String>()
        var drive: JSONObject? = null
        var driveAge: Double? = null
        try {
            val c = open("$base/drive/status.json")
            c.inputStream.use { drive = JSONObject(it.readBytes().decodeToString()) }
            if (c.lastModified > 0 && c.date > 0) driveAge = (c.date - c.lastModified) / 1000.0
        } catch (e: Exception) {
            errors["drive"] = e.shortText()
        }
        val state = getJson("$base/api/state", "state", errors)
        val nav = getJson("$base/api/nav", "nav", errors)
        return RobotSnapshot(drive, driveAge, state, nav, errors)
    }

    /** Stop navigation and send a zero velocity: the page's own Stop. */
    fun stop(base: String): String = post("$base/api/nav/stop", "{}")

    fun post(url: String, body: String): String {
        val c = URL(url).openConnection() as HttpURLConnection
        c.connectTimeout = TIMEOUT_MS
        c.readTimeout = TIMEOUT_MS
        c.requestMethod = "POST"
        c.doOutput = true
        c.setRequestProperty("Content-Type", "application/json")
        c.outputStream.use { it.write(body.toByteArray()) }
        val code = c.responseCode
        if (code !in 200..299) throw RuntimeException("HTTP $code")
        return c.inputStream.use { it.readBytes().decodeToString() }
    }

    private fun getJson(url: String, key: String, errors: MutableMap<String, String>): JSONObject? = try {
        open(url).inputStream.use { JSONObject(it.readBytes().decodeToString()) }
    } catch (e: Exception) {
        errors[key] = e.shortText(); null
    }

    private fun open(url: String): HttpURLConnection {
        val c = URL(url).openConnection() as HttpURLConnection
        c.connectTimeout = TIMEOUT_MS
        c.readTimeout = TIMEOUT_MS
        c.useCaches = false
        val code = c.responseCode
        if (code !in 200..299) throw RuntimeException("HTTP $code")
        return c
    }
}

fun Exception.shortText(): String = (message ?: javaClass.simpleName).take(80)
