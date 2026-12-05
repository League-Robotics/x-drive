package org.jointheleague.xdrive

import android.app.Activity
import android.graphics.Color
import android.graphics.Typeface
import android.os.Bundle
import android.os.Handler
import android.os.Looper
import android.text.SpannableStringBuilder
import android.text.Spanned
import android.text.style.ForegroundColorSpan
import android.text.style.RelativeSizeSpan
import android.text.style.StyleSpan
import android.view.ViewGroup.LayoutParams.MATCH_PARENT
import android.view.ViewGroup.LayoutParams.WRAP_CONTENT
import android.widget.Button
import android.widget.CheckBox
import android.widget.LinearLayout
import android.widget.ScrollView
import android.widget.TextView
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale

/**
 * What the phone heard, how it read it, what it decided and did, and what an
 * agent (posting to /trace) is thinking. Newest turn first. The same log is a
 * web page at http://PHONE:8090/log.
 */
class LogActivity : Activity() {
    companion object {
        val COLORS = mapOf(
            "heard" to "#90CAF9", "parse" to "#B0BEC5", "decide" to "#FFD54F", "answer" to "#B0BEC5",
            "action" to "#CE93D8", "result" to "#A5D6A7", "said" to "#80CBC4", "button" to "#FFFFFF",
            "issue" to "#EF9A9A", "cleared" to "#A5D6A7", "link" to "#FFCC80", "mode" to "#FFFFFF",
            "think" to "#F48FB1", "tool" to "#CE93D8", "plan" to "#FFD54F", "error" to "#EF5350",
            "mic" to "#757575", "handoff" to "#F48FB1", "agent" to "#F48FB1", "shown" to "#FFFFFF", "played" to "#80CBC4",
        )
    }

    private val ui = Handler(Looper.getMainLooper())
    private lateinit var tv: TextView
    private lateinit var cbDebug: CheckBox
    private lateinit var cbDetail: CheckBox
    private var pending = false
    private val onEvent: () -> Unit = {
        if (!pending) { pending = true; ui.postDelayed({ pending = false; render() }, 200) }
    }

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        val root = LinearLayout(this).apply { orientation = LinearLayout.VERTICAL; setBackgroundColor(Color.parseColor("#121212")); setPadding(16, 16, 16, 16) }
        val bar = LinearLayout(this).apply { orientation = LinearLayout.HORIZONTAL }
        bar.addView(TextView(this).apply {
            text = "Log"; textSize = 20f; setTextColor(Color.parseColor("#F2A900")); setTypeface(null, Typeface.BOLD)
            layoutParams = LinearLayout.LayoutParams(0, WRAP_CONTENT, 1f)
        })
        cbDetail = CheckBox(this).apply { text = "detail"; isChecked = true; setTextColor(Color.LTGRAY); setOnCheckedChangeListener { _, _ -> render() } }
        cbDebug = CheckBox(this).apply { text = "mic debug"; setTextColor(Color.LTGRAY); setOnCheckedChangeListener { _, _ -> render() } }
        bar.addView(cbDetail); bar.addView(cbDebug)
        bar.addView(Button(this).apply { text = "Back"; setOnClickListener { finish() } })
        root.addView(bar)
        tv = TextView(this).apply { textSize = 13f; setTextColor(Color.parseColor("#E0E0E0")); typeface = Typeface.MONOSPACE; setTextIsSelectable(true) }
        root.addView(ScrollView(this).apply { addView(tv); layoutParams = LinearLayout.LayoutParams(MATCH_PARENT, 0, 1f) })
        setContentView(root)
    }

    override fun onResume() { super.onResume(); Hub.listeners += onEvent; render() }
    override fun onPause() { Hub.listeners -= onEvent; super.onPause() }

    private fun render() {
        val fmt = SimpleDateFormat("HH:mm:ss", Locale.US)
        val evs = Hub.events.filter { cbDebug.isChecked || !it.debug }.takeLast(400)
        // Group: each turn's lines together, turns and loose lines ordered by their newest line, newest first.
        val groups = LinkedHashMap<String, MutableList<Hub.Event>>()
        for (e in evs) groups.getOrPut(if (e.turn > 0) "t${e.turn}" else "e${e.id}") { mutableListOf() } += e
        val ordered = groups.values.sortedByDescending { g -> g.maxOf { it.id } }
        val b = SpannableStringBuilder()
        for (g in ordered) {
            val first = g.first()
            if (first.turn > 0) {
                b.append("── turn ${first.turn} · ${fmt.format(Date(first.t))} ──\n", ForegroundColorSpan(Color.parseColor("#F2A900")), Spanned.SPAN_EXCLUSIVE_EXCLUSIVE)
            }
            for (e in g) {
                val color = Color.parseColor(COLORS[e.kind] ?: "#E0E0E0")
                val src = if (e.source != "phone" && e.source != "mic") "[${e.source}] " else ""
                b.append(if (first.turn > 0) "  " else "${fmt.format(Date(e.t))} ")
                b.append(e.kind.padEnd(7), ForegroundColorSpan(color), Spanned.SPAN_EXCLUSIVE_EXCLUSIVE)
                val start = b.length
                b.append(src + e.text + "\n")
                b.setSpan(ForegroundColorSpan(color), start, b.length, Spanned.SPAN_EXCLUSIVE_EXCLUSIVE)
                if (e.kind == "heard" || e.kind == "decide" || e.kind == "think") b.setSpan(StyleSpan(Typeface.BOLD), start, b.length, Spanned.SPAN_EXCLUSIVE_EXCLUSIVE)
                if (cbDetail.isChecked && e.detail.isNotBlank()) {
                    val s = b.length
                    b.append(e.detail.lines().joinToString("") { "         $it\n" })
                    b.setSpan(ForegroundColorSpan(Color.parseColor("#8A8A8A")), s, b.length, Spanned.SPAN_EXCLUSIVE_EXCLUSIVE)
                    b.setSpan(RelativeSizeSpan(0.9f), s, b.length, Spanned.SPAN_EXCLUSIVE_EXCLUSIVE)
                }
            }
            b.append("\n")
        }
        tv.text = if (b.isEmpty()) "Nothing yet. Press TALK and say something." else b
    }
}
