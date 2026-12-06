# X-drive robot: phone (League XDrive app)

An Android phone as the robot's user interface and audio device: it shows
what the robot is doing and what is wrong, speaks problems aloud, takes voice
commands, and lets the robot use the phone's microphone and speaker over HTTP.
Later it may also give the robot a network connection.

Kotlin, plain Android (no AndroidX), package `org.jointheleague.xdrive`,
minSdk 24 (Android 7), target 34.

![The app on the Moto G Play, robot off](docs/screen_moto.png)

## The phones (2026-12-05)

| Phone | Serial | Android | USB debugging | Notes |
|---|---|---|---|---|
| Moto G Play (2016, `harpia`) | ZY223VHVGG | 7.1.1 (API 25) | on, Mac authorised | Google app (speech recognizer) and Google TTS present. On Robot_Garage as 192.168.5.235 (DHCP, from 2026-12-05; Busboom Mesh still saved). The development phone. |
| Pixel 2 | HT8621A03457 | not read yet | off (USB shows MTP only, 18d1:4ee1) | Turn on: Settings > About phone, tap Build number 7 times; Developer options > USB debugging; accept the Mac's key. |

## What it does

- **Status**: every 1.5 s it reads Golem's page (default `http://192.168.4.100`,
  change with *Robot…*): `/drive/status.json` (thor, xdrive_base), `/api/state`
  and `/api/nav` (vidar). Shows drive state, battery, odometry, pose in the
  shop, sensor ages, tilt.
- **Problems** (`Diagnosis.kt`): robot page unreachable, drive status stale,
  battery below 11.0 V (warn) or 10.4 V (xdrive_base's stop level), drive note,
  picked up, tilted, getting unstuck, traction gave up, slow control loop,
  lidar or cameras silent, nav blocked. The panel is green, amber or red.
  A problem is spoken once when it appears.
- **STOP** button: `POST /api/nav/stop` (the page's own Stop: stops nav and
  sends a zero velocity). It does not stop a `xd goto` started on thor.
- **TALK** button, or the **hands-free** switch (keeps listening; an utterance
  counts only if it names the robot: "robot", "golem", "x drive", "hey …",
  except "stop", which always counts). Commands (`Commands.kt`): *stop*,
  *help me* / *what's wrong*, *status* / *how are you*, *battery*,
  *where are you*, *what can I say*. Nothing it hears starts the robot moving.
  Speech recognition is Google's (`SpeechRecognizer`); on this old phone it
  needs a network.

## Voice: "Hey Golem" (since 2026-12-05)

The mic listens all the time but ignores everything until an utterance **starts with**
"Hey Golem" (the recogniser's "gollum", "goal em" also count; in the middle of a
sentence it does not). That opens a conversation (a rising tone): everything said is
handed to the voice agent until "Goodbye Golem" or 15 s with nobody talking (time
waiting for the agent or hearing its answer doesn't count; a falling tone closes it).
"Stop" (a short utterance) stops the robot at any time, conversation or not, on the
phone itself. TALK opens a conversation without the wake phrase. With no agent
connected, the keyword rules answer (stop, help me, status, battery, where are you).
Problems are shown, not spoken. The recogniser beeps on the notification stream, so
the app sets that stream to 0 at start (the robot's voice is on the media stream).

The agent is `pis/voice_agent/agent.py` on heimdall (`xdrive-voice.service`, role
`xdrive_voice`): Claude (`claude-opus-5-5`, effort low) with tools to read the robot,
drive to inside tags (wall 5, 6, 7; ceiling 8 to 14), under camera 7, to a point,
turn, nudge, find itself, tour and stop. Its log, with each turn's thinking, tool calls
and results, is the **Voice tab** of Golem's page, http://192.168.4.100/#voice.

## The phone's own Claude (since 2026-12-05)

The phone has its own battery and its own line to Claude, so it keeps working when the
robot is off (`PhoneBrain.kt`, `com.anthropic:anthropic-java`, `claude-opus-5-5`, effort low).
Who answers a conversation:

1. The robot's voice agent, if it has polled the phone in the last 6 s (it can drive).
2. Otherwise the phone's own Claude. Each request it gets includes the phone's view: whether
   Golem's page answers and for how long it hasn't, whether the robot's agent is connected,
   the robot's problems, the phone's battery and its Wi-Fi network. It can read the robot's
   status and send STOP. It cannot drive. If the robot looks off, it says so once.
3. With no key, or the key refused, the keyword rules.

The top line shows the link and the brain, for example `● robot off? · brain: phone's own Claude`.
The phone checks its key against the API every 60 s (every 20 s while it's failing). The
states are OK, no internet, key rejected and error. Its log goes to the phone's `/heard`
(source `phone-claude`) and, when the robot is up, to the Voice tab.

The key is not in the APK or in git. Push it over adb: the receiver accepts only
the adb shell (DUMP permission), keeps the key in the app's private prefs, and never logs
it. It replies `state=OK …` once Claude has accepted the key:

```bash
cd x-drive   # the key is ANTHROPIC_API_KEY in .env
python3 - <<'EOF'
import re, subprocess, shlex
k = next(m.group(1).strip().strip('"\'') for l in open('.env')
         if (m := re.match(r'^(?:export\s+)?ANTHROPIC_API_KEY=(.*)$', l.rstrip('\n'))))
r = subprocess.run(['adb', '-s', 'ZY223VHVGG', 'shell', 'am broadcast -a org.jointheleague.xdrive.SET_API_KEY '
                    '-n org.jointheleague.xdrive/.SetKeyReceiver --es key ' + shlex.quote(k)],
                   capture_output=True, text=True)
print((r.stdout + r.stderr).replace(k, '***'))
EOF
```

## The phone's audio API (port 8090)

`AudioService`, a foreground service, so it keeps going with the screen off.
Over Wi-Fi at `http://PHONE_IP:8090/`, or over USB after
`adb forward tcp:8090 tcp:8090` at `http://localhost:8090/`.

| Request | Does |
|---|---|
| `GET /health` | `{"ok", "tts", "speaking", "mic_busy", "robot_reachable", "last_event"}` |
| `POST /say` | body: text, or `{"text": "..."}`; spoken |
| `POST /play` | body: a sound file (WAV; `Content-Type: audio/mpeg` or `audio/ogg` for those); played |
| `GET /mic.wav?secs=3` | records the mic (16 kHz mono 16-bit, up to 30 s), returns WAV; 409 if busy |
| `GET /heard?since=ID` | events after ID: `heard` (speech recognised), `said`, `did`, `mic`, `shown`, `error` |
| `POST /show` | body: text; shown on the phone's screen as "Robot says: …" |
| `POST /trace` | an agent's step into the log: `{kind, text, detail, turn, source}`; `kind: "said"` is spoken |
| `GET /log` | the phone's own log as a page (the robot's Voice tab is the main view) |

```bash
curl -X POST --data-binary "Battery is low" http://localhost:8090/say
curl -o mic.wav "http://localhost:8090/mic.wav?secs=3"
curl "http://localhost:8090/heard?since=0"
```

Checked 2026-12-05 on the Moto over USB: `/health`, `/say` (spoken),
`/mic.wav` (2 s, real signal, peak 23870), `/heard`.

## Joining a Wi-Fi network from adb

Android 7 has no `cmd wifi`, and the Moto is not rooted, so the app joins
networks itself (`WifiJoinReceiver`; only the adb shell can send it, Android 9
and older). The Robot_Garage password is `ROBOT_GARAGE_WIFI_PASSWORD` in the
home-network repo's `.env`, the same one `pis/flash.sh` uses.

```bash
adb -s ZY223VHVGG shell am broadcast -a org.jointheleague.xdrive.JOIN_WIFI \
    -n org.jointheleague.xdrive/.WifiJoinReceiver --es ssid Robot_Garage --es psk "'$PSK'"
```

## Build and install

Needs JDK 17 (`brew install openjdk@17`) and the Android SDK from
`brew install --cask android-commandlinetools` (platform 34, build-tools 34).
`local.properties` (not in git) holds `sdk.dir=/opt/homebrew/share/android-commandlinetools`.

```bash
cd phone
export JAVA_HOME=/opt/homebrew/opt/openjdk@17
./gradlew assembleDebug
adb -s ZY223VHVGG install -r app/build/outputs/apk/debug/app-debug.apk
adb -s ZY223VHVGG shell pm grant org.jointheleague.xdrive android.permission.RECORD_AUDIO
adb -s ZY223VHVGG shell am start -n org.jointheleague.xdrive/.MainActivity
adb -s ZY223VHVGG exec-out screencap -p > docs/screen.png
```

## Not done yet

- Not tested against the running robot (it was off when the Moto joined
  Robot_Garage). The Moto has no fixed address yet; a DHCP reservation on the
  robot router would let the Pis find its audio API.
- Voice commands were not tested by speaking (only the API's say and mic).
- The robot side does not use the audio API yet: a node on a Pi could poll
  `/heard` and post `/say` and `/show`.
- No network-sharing (USB tethering to a Pi) yet.
- Mounting the phone on the robot.
