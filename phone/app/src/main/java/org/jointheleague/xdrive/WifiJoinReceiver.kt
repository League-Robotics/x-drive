package org.jointheleague.xdrive

import android.content.BroadcastReceiver
import android.content.Context
import android.content.Intent
import android.net.wifi.WifiConfiguration
import android.net.wifi.WifiManager
import android.util.Log

/**
 * Join a WPA2 network from adb (Android 7 has no `cmd wifi`):
 *
 *   adb shell am broadcast -a org.jointheleague.xdrive.JOIN_WIFI \
 *       -n org.jointheleague.xdrive/.WifiJoinReceiver --es ssid Robot_Garage --es psk '...'
 *
 * Only callers holding android.permission.DUMP (the adb shell, not apps) can send it.
 * The network is added (or updated) and connected to, and the others are left saved.
 * Works up to Android 9; Android 10+ apps cannot add networks this way.
 */
class WifiJoinReceiver : BroadcastReceiver() {
    @Suppress("DEPRECATION")
    override fun onReceive(ctx: Context, intent: Intent) {
        val ssid = intent.getStringExtra("ssid") ?: return result("no ssid")
        val psk = intent.getStringExtra("psk") ?: return result("no psk")
        val wm = ctx.applicationContext.getSystemService(Context.WIFI_SERVICE) as WifiManager
        if (!wm.isWifiEnabled) wm.isWifiEnabled = true
        val quoted = "\"$ssid\""
        val conf = WifiConfiguration().apply {
            SSID = quoted
            preSharedKey = "\"$psk\""
            allowedKeyManagement.set(WifiConfiguration.KeyMgmt.WPA_PSK)
        }
        val old = wm.configuredNetworks?.firstOrNull { it.SSID == quoted }
        var id = if (old != null) { conf.networkId = old.networkId; wm.updateNetwork(conf) } else wm.addNetwork(conf)
        if (id == -1 && old != null) id = old.networkId     // saved by someone else: can't update it, just use it
        if (id == -1) return result("addNetwork failed")
        val ok = wm.enableNetwork(id, true) && wm.reconnect()
        wm.saveConfiguration()
        result("ssid=$ssid id=$id connecting=$ok")
    }

    private fun result(msg: String) {
        Log.i("XDriveWifi", msg)
        resultData = msg
    }
}
