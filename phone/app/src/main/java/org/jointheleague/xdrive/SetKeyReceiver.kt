package org.jointheleague.xdrive

import android.content.BroadcastReceiver
import android.content.Context
import android.content.Intent
import kotlin.concurrent.thread

/**
 * Put the phone's own Anthropic API key on it, from adb (never in the APK or the repo):
 *
 *   adb shell am broadcast -a org.jointheleague.xdrive.SET_API_KEY \
 *       -n org.jointheleague.xdrive/.SetKeyReceiver --es key "'sk-ant-...'"
 *
 * --es key "''" removes it. Only the adb shell can send this (android.permission.DUMP).
 * The reply says whether the key works; the key itself is never logged.
 */
class SetKeyReceiver : BroadcastReceiver() {
    override fun onReceive(ctx: Context, intent: Intent) {
        Hub.init(ctx); PhoneBrain.init(ctx)
        val key = intent.getStringExtra("key")?.trim()
        PhoneBrain.setKey(key?.ifBlank { null })
        val pending = goAsync()
        thread {
            val st = if (PhoneBrain.hasKey()) PhoneBrain.check() else PhoneBrain.State.NO_KEY
            Hub.log("brain", if (PhoneBrain.hasKey()) "phone's own API key set from adb: ${PhoneBrain.stateNote}" else "phone's API key removed")
            pending.resultData = "state=$st ${PhoneBrain.stateNote}"
            pending.finish()
        }
    }
}
