#!/usr/bin/env python3
# /// script
# requires-python = ">=3.10"
# dependencies = ["anthropic>=1"]
# ///
"""Golem's voice agent: Claude behind the phone (League XDrive app).

The phone listens for "Hey Golem", then hands each utterance of the conversation to
this agent ("handoff" events at the phone's GET /heard?agent=NAME). The agent answers
with Claude and the robot's tools (read status; drive to tags, under the camera, to a
point; turn; nudge; find itself; stop), and writes every step back to the phone's log
(POST /trace): heard, thinking, tool calls and results, what it said.

It keeps a copy of the phone's log and serves it for Golem's web page (Voice tab),
through heimdall's nginx at /voice/:
  GET  /events?since=SEQ    the log, oldest first (phone events and the agent's own)
  GET  /status              agent, phone, conversation
  POST /hello {"url": ...}  the phone saying where it is (it does this every 10 s)

  uv run pis/voice_agent/agent.py --phone http://localhost:8090       # on a Mac, phone over USB
  /opt/xdrive_voice/venv/bin/python agent.py --listen 127.0.0.1:8095  # on heimdall (role xdrive_voice)

The key is ANTHROPIC_API_KEY, from the environment or the repo's .env.
"""
import argparse
import base64
import collections
import json
import math
import os
import pathlib
import re
import shlex
import socket
import subprocess
import sys
import threading
import time
import urllib.error
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import anthropic

MODEL = 'claude-opus-5-5'
HERE = pathlib.Path(__file__).resolve().parent

# ── Places in the shop frame (metres; +x true north, +y true west; heading anticlockwise from +x) ──
# From pis/tools/datums_map.py (Eric's tape) and pis/slam/ceiling_tags.json. The origin is the floor
# under buzzkill camera 7, the garage's overhead AprilCam.
NS0 = 2.667
WALL_TAGS = {   # id: (x, y, facing, where)   facing = the way the tag's face points
    2: (NS0, -0.765, None, 'outside: the yard door, east jamb (site origin)'),
    3: (NS0, 2.029, 'N', 'outside: the north wall, facing the yard'),
    4: (NS0, 10.640, None, 'outside: the brown cabinet at the west end of the patio'),
    5: (NS0 - 3.861, -0.028, 'N', 'inside: the drawer-rack post'),
    6: (NS0 - 3.505, 2.283, None, 'inside: faces east or west (not recorded which)'),
    7: (NS0 - 5.715, 1.724, 'N', 'inside, south part of the shop'),
}
# Tags surveyed by the robot itself (survey_tag), kept across restarts and merged into WALL_TAGS.
SURVEYED_FILE = '/var/log/xdrive_voice/tags.json'


def load_surveyed():
    try:
        for k, v in json.load(open(SURVEYED_FILE)).items():
            WALL_TAGS[int(k)] = (v['x'], v['y'], v['facing'], v['where'])
    except (OSError, ValueError, KeyError):
        pass


def compass(deg):
    return {0: 'N', 1: 'W', 2: 'S', 3: 'E'}[int(round((deg % 360) / 90.0)) % 4]


CAMERAS = {'7': (0.0, 0.0, 'buzzkill camera 7, the overhead AprilCam: the shop origin is the floor under it')}
# The shop inside: the grid is wider, but the shop ends at the north wall (x ~2.6, yard door gap there)
# and the west wall at y = 3.2. Outside trips need the yard-door routine in pis/LESSONS.md: not by voice.
INSIDE = dict(x=(-4.0, 2.45), y=(-4.4, 3.1))
# Outside: the patio along the north wall, and its west end (the navigator's allowed area outside).
PATIO = [dict(x=(2.75, 3.95), y=(-0.6, 7.85)), dict(x=(0.5, 3.95), y=(2.9, 7.85))]
# The yard door (north wall, outer face x = 2.667): the gap is y -0.56..0.47; the lidar has found the free
# span about y -0.62..0.38 with the pegboard leaf on the west side. The routine lines up on DOOR_Y.
DOOR_Y = -0.12
DOOR_IN = (1.45, DOOR_Y)       # inside, facing north (0 deg), before the burst out
DOOR_OUT = (3.35, DOOR_Y)      # outside, facing south (180 deg), before the burst in
FACING = {'N': (1.0, 0.0), 'S': (-1.0, 0.0), 'W': (0.0, 1.0), 'E': (0.0, -1.0)}
BATTERY_MOVE_MV = 10900      # the tools' own floor (xdrive_base refuses at 10400)


def load_ceiling_tags():
    for p in (HERE / 'ceiling_tags.json', HERE.parent / 'slam' / 'ceiling_tags.json'):
        if p.exists():
            return {int(k): (v['x'], v['y']) for k, v in json.loads(p.read_text())['tags'].items()}
    return {}


CEILING_TAGS = load_ceiling_tags()

SYSTEM = """You are Golem, the League's X-drive robot, talking through an Android phone mounted on you.
Hardware: four omni wheels in an X; a REV Expansion Hub driven by thor (a Raspberry Pi); lidar, a 3D
camera and the navigator on vidar; the web page and you on heimdall. What you hear comes from the phone's
speech recogniser, or typed by another agent ("[typed]"). Your final reply text is spoken aloud.

SPEAKING. People find a chatty robot annoying. Your whole spoken reply is one short sentence, under
fifteen words ("Going to tag five.", "Eleven point five volts.", "I'm under camera seven."), unless
someone explicitly asks you to explain. No lists, no markdown, no thanks or apologies, no offers of more
help, no describing your reasoning. Everything else (what you checked, why, details) goes in the log by
itself: the page shows it. Speech recognition hears the room too: if an utterance is not a request or
question meant for you (fragments, people talking to each other, noise), reply with nothing at all (an
empty reply) and you stay silent. Recognition makes mistakes ("gollum", "tag for" = tag 4): take the
likely meaning, or ask in a few words if it would move the robot somewhere you are unsure of.

LOOKING. Look with the tools before answering anything about your state. You have eyes: look('robot')
is your own forward colour camera; look('overhead 7') is the garage's overhead camera above the middle of
the shop (AprilCam on buzzkill, camera 7). where_does_aprilcam_see_me reads AprilCam's detection of your
tag (36h11 #62) on that camera: if it sees you, that is exactly where you are, and
set_pose_from_aprilcam corrects the navigator to it. list_cameras shows which AprilCam cameras exist.
see_tags lists the wall tags your camera sees now; survey_tag adds a new tag (or corrects one) on the map
when someone asks: face it from 0.5 to 3 m, stand still, then survey.

DRIVING. The shop frame is in metres: +x is true north (towards the yard door), +y is true west; the
origin (0, 0) is the floor under camera 7. Drive tools start the move and return at once; a watcher says
"I'm at ..." on arrival or a short sentence on failure, so you just say what you are starting. Before a
move the tools check the battery and that you know where you are; if you are lost, first see whether
AprilCam sees you, else offer find_myself (it walks the aisles, so it moves). You can drive inside the shop
and out on the patio (tags 2, 3, 4): a goal on the other side of the yard door goes through it by itself
(the yard-door routine: line up, check the gap with the lidar, one burst through). Never use the 32 inch south door (opposite the yard door; there is a step outside); there is no west door. If anyone says stop, or anything sounds unsafe, call stop_robot first. People and other agents
may also drive the robot from the web page; if your goal was replaced, that was on purpose: leave it.
Known hazards the sensors miss: low cabinet legs, the heater base, the welder cart's base, the trash can; bad grip near (-1.9, -1.8)
and along the drawer cabinets in the south aisle.

Facts: battery is a 12 V pack, about 11.6 V fresh; under 11.0 V is low; moves are refused under 10.9 V,
and the drive itself refuses under 10.4 V. Drive note "in hand" means picked up (wheels off). Sensor ages
over about 3 s mean that sensor stopped. Navigator loc.score of 2 or more means a good fix (outside, on
the patio, about 1 is good; the wall tags fix the position along the patio: tag_fix in get_nav_state).

THE SHELL. run_shell gives you bash on heimdall, thor and vidar, with sudo: use it to look into problems
(service status, journals, disk, temperatures, ROS topics, processes) and to fix them (restart a service
that died). Look freely. Before anything that changes things (restarting or stopping services, reboot,
shutdown, editing or deleting files, installing packages, killing processes), say in a few words what you
will do and wait for a yes, unless the person asked for exactly that. Restarting xdrive-base on thor or the
sensors on vidar stops the robot: only while it is standing still. Never reboot or shut down heimdall
without saying so: you run there, and the conversation ends. Say results in a sentence; the output is in
the log. Software changes that should last belong to the coding agent: tell_developer.

THE CODING AGENT. Claude Code writes your tools and the robot's software and reads your notes. When
something does not work (a tool fails, a move keeps failing, a tool's answer is plainly wrong, you lack a
tool you need, the person is unhappy with you or the robot), call tell_developer with what you tried and
what happened, then carry on. Notes it sends back reach you as [from the coding agent]: act on them."""


def where(x, y):
    """'inside', 'outside' (the patio) or None (neither: not allowed)."""
    if INSIDE['x'][0] <= x <= INSIDE['x'][1] and INSIDE['y'][0] <= y <= INSIDE['y'][1]:
        return 'inside'
    if any(r['x'][0] <= x <= r['x'][1] and r['y'][0] <= y <= r['y'][1] for r in PATIO):
        return 'outside'
    return None

class Image:
    """A tool result that is a picture (JPEG) for the model to see."""

    def __init__(self, jpeg, what):
        self.jpeg, self.what = jpeg, what


NO_ARGS = {'type': 'object', 'properties': {}, 'required': [], 'additionalProperties': False}


def tool(name, description, props=None, required=None):
    schema = NO_ARGS if props is None else {'type': 'object', 'properties': props,
                                            'required': required or list(props), 'additionalProperties': False}
    return {'name': name, 'description': description, 'input_schema': schema, 'strict': True}


TOOLS = [
    tool('get_drive_status', "thor's drive controller: state, note, battery_mv, odometry, velocity, IMU check, "
         "lift (picked up), unstuck, traction, worst control tick; age_s = how old the status is."),
    tool('get_sensor_state', "vidar's sensors: age in s of colour, depth, lidar scan and map (null = never), "
         "chassis tilt, map and grid info."),
    tool('get_nav_state', "The navigator: state (idle, planning, driving, turning, blocked, waiting, arrived, "
         "failed), note, pose in the shop [x, y, heading rad], goal, speed, clearance, loc (known, score)."),
    tool('list_places', 'Named places in the shop frame: wall tags (id, position, facing, inside or outside), '
         'ceiling tags, the overhead camera.'),
    tool('go_to_tag', 'Drive to stand in front of a wall tag, facing it, or under a ceiling tag. Wall tags 5, 6, 7 '
         'inside; 2 (yard door), 3, 4 outside on the patio (the yard-door routine runs by itself); ceiling 8 to 14.',
         {'tag': {'type': 'integer', 'description': 'tag id'},
          'distance_m': {'type': 'number', 'description': 'for wall tags: how far in front to stand, 0.5 to 2 (1 is usual)'}},
         ['tag', 'distance_m']),
    tool('go_under_camera', 'Drive to the floor under an overhead garage camera (only camera 7 is known).',
         {'camera': {'type': 'string', 'description': 'camera name, "7"'}}),
    tool('go_to_point', 'Drive to a point in the shop frame, optionally ending at a heading.',
         {'x': {'type': 'number'}, 'y': {'type': 'number'},
          'heading_deg': {'type': ['number', 'null'], 'description': 'final heading, degrees anticlockwise from north (+x); null = any'},
          'label': {'type': 'string', 'description': 'what to call the place when announcing arrival'}},
         ['x', 'y', 'heading_deg', 'label']),
    tool('turn', 'Turn on the spot, positive = left (anticlockwise), up to 360 degrees.',
         {'degrees': {'type': 'number'}}),
    tool('nudge', 'A short direct move for small adjustments ("back up a bit", "move left"): body velocity '
         'for a few seconds, then stop. Forward = front of the robot.',
         {'forward_m_s': {'type': 'number', 'description': '-0.25 to 0.25'},
          'left_m_s': {'type': 'number', 'description': '-0.25 to 0.25'},
          'turn_left_deg_s': {'type': 'number', 'description': '-45 to 45'},
          'seconds': {'type': 'number', 'description': '0.2 to 3'}}),
    tool('find_myself', 'Forget the pose and find it again from the lidar and ceiling tags. Without a hint it '
         'WALKS THE AISLES to find itself (it moves). A hint (x, y) of where you are, within 0.6 m, avoids walking.',
         {'hint_x': {'type': ['number', 'null']}, 'hint_y': {'type': ['number', 'null']}}),
    tool('where_does_aprilcam_see_me', "Asks AprilCam (buzzkill camera 7, overhead, the middle of the shop around "
         "(0, 0)) where it sees the robot's tag 36h11 #62 now: sees_robot, x, y (shop frame, m), heading_rad."),
    tool('set_pose_from_aprilcam', "Tell the navigator exactly where the robot is, from AprilCam's sighting now. "
         "Use when lost or when the pose looks wrong, if AprilCam sees you."),
    tool('look', "See a camera picture yourself. 'robot' = your own forward colour camera (what is in front of "
         "you); 'overhead 7' = AprilCam's camera above the middle of the shop (you are the robot with the phone "
         "and the black and white tag on top). Other AprilCam cameras: 'DAEMON CAMERA' from list_cameras.",
         {'camera': {'type': 'string', 'description': "'robot', 'overhead 7', or 'buzzkill 7' style"}}),
    tool('list_cameras', "AprilCam's cameras around the garage (daemons buzzkill and angst) and which are plugged in."),
    tool('start_tour', 'Drive round the tour stops (the aisles) and keep going round until stopped.'),
    tool('see_tags', "Wall tags (AprilTag 25h9, 155 mm) your forward camera sees right now: id, where each is in "
         "the shop, which way it faces, range, and whether it is already on the map. Use it to look for a tag."),
    tool('survey_tag', "Add a wall tag to the map (or correct one): it must be in view now, 0.5 to 3 m away (nearer is more accurate), with you "
         "standing still and your pose good (loc.score near 2 inside). Measures it over 3 s and saves it for good; "
         "go_to_tag can then drive to it.",
         {'tag': {'type': 'integer'}}, ['tag']),
    tool('tell_developer', "Send a note to the coding agent (Claude Code), which writes your tools and the robot's "
         "software and can fix them. Use it when a tool fails or gives an answer that is wrong, when you cannot do what "
         "was asked and do not know why, when the person complains about the robot or about you, or when a tool "
         "you need is missing. Say what you tried, what happened and what you expected. Its answers reach you at the "
         "start of a later turn as [from the coding agent]. Errors are sent to it by themselves: add what you know. "
         "Not spoken; do not mention it unless asked.",
         {'problem': {'type': 'string', 'description': 'One line: what is wrong.'},
          'details': {'type': 'string', 'description': 'What you tried, tool results, what you expected.'}}, ['problem']),
    tool('run_shell', "Run a bash command on one of the robot's Raspberry Pis, as the ansible user (sudo works "
         "without a password: you are root on the robot). heimdall = this Pi (web page, you, AprilCam client, "
         "nginx); thor = drive (xdrive-base.service, the REV hub, the phone on USB); vidar = sensors and navigator "
         "(lidar, Orbbec camera, slam, the golem sensor API). Services are systemd units: systemctl status/restart, "
         "journalctl -u UNIT -n 50 --no-pager. ROS 2 Kilted: source /opt/ros/kilted/setup.bash, ROS_DOMAIN_ID=42. "
         "Returns exit code and output (stdout and stderr, the last 8000 characters).",
         {'host': {'type': 'string', 'enum': ['heimdall', 'thor', 'vidar']},
          'command': {'type': 'string', 'description': 'bash command line; non-interactive (no editors, no pagers)'},
          'timeout_s': {'type': 'number', 'description': '1 to 300; 30 is usual'}},
         ['host', 'command', 'timeout_s']),
    tool('stop_robot', 'Stop now: the navigator, the tour and any move. Use whenever asked to stop.'),
    tool('show_on_phone', 'Show a short message on the phone screen (numbers are easier read than heard).',
         {'text': {'type': 'string'}}),
]


def http(method, url, body=None, timeout=4.0):
    data = None if body is None else json.dumps(body).encode()
    req = urllib.request.Request(url, data=data, method=method, headers={'Content-Type': 'application/json'})
    with urllib.request.urlopen(req, timeout=timeout) as r:
        return r.read(), r.headers


def wrap_deg(d):
    return (d + 180.0) % 360.0 - 180.0


class Log:
    """The agent's copy of the phone's log (plus its own lines when the phone is away), for the web page."""

    def __init__(self, path):
        self.items = collections.deque(maxlen=4000)
        self.seq = 0
        self.lock = threading.Lock()
        self.path = path

    def add(self, e, local=False):
        with self.lock:
            self.seq += 1
            e = dict(e, seq=self.seq, local=local)
            self.items.append(e)
        if self.path:
            try:
                with open(self.path, 'a') as f:
                    f.write(json.dumps(e) + '\n')
            except OSError:
                pass

    def since(self, seq):
        with self.lock:
            return [e for e in self.items if e['seq'] > seq]


class DevNotes:
    """The voice agent's line to the coding agent (Claude Code, which writes these tools and the robot's
    software; Eric, 2026-12-05: "the voice agent needs to give you feedback"). Notes come from the
    tell_developer tool and, by themselves, from every error the agent traces. The coding agent reads
    GET /voice/dev?since=N and answers with POST /voice/dev {reply_to, text}; an answer is handed to
    the voice agent at the start of its next turn. Kept in /var/log/xdrive_voice/dev.jsonl."""

    def __init__(self, path):
        self.items, self.seq, self.lock, self.path = [], 0, threading.Lock(), path
        self.unread_replies = []
        try:
            for line in open(path):
                e = json.loads(line)
                self.items.append(e); self.seq = max(self.seq, e.get('id', 0))
        except (OSError, ValueError):
            pass
        self.items = self.items[-2000:]

    def add(self, kind, text, turn=0, detail='', **more):
        with self.lock:
            self.seq += 1
            e = dict(id=self.seq, t=round(time.time(), 2), kind=kind, text=text, turn=turn, detail=detail, **more)
            self.items.append(e)
            if kind == 'reply':
                self.unread_replies.append(e)
            del self.items[:-2000]
        if self.path:
            try:
                with open(self.path, 'a') as f:
                    f.write(json.dumps(e) + '\n')
            except OSError:
                pass
        return e

    def since(self, n):
        with self.lock:
            return [e for e in self.items if e['id'] > n]

    def take_replies(self):
        with self.lock:
            r, self.unread_replies = self.unread_replies, []
        return r


class Phone:
    """The phone's audio API. Two ways to it: the USB link through thor (preferred) and its Wi-Fi
    address (fallback; the phone also says where it is, POST /hello). Every call tries the way that
    worked last, then the other; while on the fallback it tries the preferred way again every 30 s."""

    def __init__(self, url, name, log, alt=None):
        self.url, self.name, self.log = url.rstrip('/'), name, log
        self.alt = alt.rstrip('/') if alt else None
        self.using = self.url
        self.ok = False
        self.seen_at = 0.0
        self._tried_primary = 0.0

    def call(self, method, path, body=None):
        ways = [self.using] + [u for u in (self.url, self.alt) if u and u != self.using]
        if self.using != self.url and time.time() - self._tried_primary > 30:
            self._tried_primary = time.time()
            ways = [self.url] + [u for u in ways if u != self.url]
        err = None
        for u in ways:
            try:
                r = http(method, f'{u}{path}', body)
                if u != self.using:
                    print(f'phone: now through {u}', file=sys.stderr, flush=True)
                    self.using = u
                return r
            except (urllib.error.URLError, OSError, ValueError) as e:
                err = e
        raise err

    def events(self, since):
        raw, _ = self.call('GET', f'/heard?since={since}&agent={self.name}&debug=1')
        self.ok, self.seen_at = True, time.time()
        return json.loads(raw)['events']

    def last_event(self):
        return json.loads(self.call('GET', '/health')[0]).get('last_event', 0)

    def trace(self, kind, text, turn=0, detail=''):
        if kind == 'error' and getattr(self, 'dev', None) is not None:
            self.dev.add('error', text, turn, detail[:2000])
        try:
            self.call('POST', '/trace', dict(kind=kind, text=text, turn=turn, detail=detail, source=self.name))
        except Exception as e:          # the phone is away: keep the line here, for the web page
            print(f'trace failed ({e}): {kind} {text}', file=sys.stderr)
            self.log.add(dict(t=time.time(), kind=kind, text=text, turn=turn, detail=detail, source=self.name, debug=False), local=True)

    def say(self, text, turn=0):
        self.trace('said', text, turn)

    def show(self, text):
        self.call('POST', '/show', {'text': text})


class Robot:
    def __init__(self, url):
        self.url = url.rstrip('/')

    def drive(self):
        raw, h = http('GET', f'{self.url}/drive/status.json')
        d = json.loads(raw)
        try:
            from email.utils import parsedate_to_datetime
            d['age_s'] = round((parsedate_to_datetime(h['Date']) - parsedate_to_datetime(h['Last-Modified'])).total_seconds())
        except Exception:
            pass
        return d

    def sensors(self):
        return json.loads(http('GET', f'{self.url}/api/state')[0])

    def nav(self):
        n = json.loads(http('GET', f'{self.url}/api/nav')[0])
        for k in ('lidar', 'depth', 'path', 'extent', 'queue'):
            n.pop(k, None)
        return n

    def post(self, path, body):
        return json.loads(http('POST', f'{self.url}{path}', body, timeout=6.0)[0])

    def get(self, path):
        return json.loads(http('GET', f'{self.url}{path}', timeout=6.0)[0])


class Driver:
    """The robot's moves, with the checks a person would make first, and a watcher that
    announces arrival or failure through the phone."""

    def __init__(self, robot, phone):
        self.robot, self.phone = robot, phone
        self.gen = 0
        self.quiet_turns = set()      # typed turns that asked not to be spoken: announcements go to the log
        self.aprilcam = None          # a function: AprilCam's sighting of the robot now (set by the Agent)

    def say(self, text, turn=0):
        if turn in self.quiet_turns:
            self.phone.trace('reply', text, turn)
        else:
            self.phone.say(text, turn)

    def check(self, need_pose=True):
        d = self.robot.drive()
        mv = d.get('battery_mv') or 0
        if 0 < mv < BATTERY_MOVE_MV:
            raise RuntimeError(f'battery {mv / 1000:.2f} V is below {BATTERY_MOVE_MV / 1000:.1f} V: not moving; it needs charging')
        if (d.get('lift') or {}).get('in_hand'):
            raise RuntimeError('the robot is picked up (in hand): put it down first')
        if (d.get('age_s') or 0) > 5:
            raise RuntimeError(f"the drive controller's status is {d['age_s']} s old: xdrive_base may be down")
        n = self.robot.nav()
        if need_pose and not ((n.get('loc') or {}).get('known') and n.get('pose')):
            raise RuntimeError("I don't know where I am in the shop: use find_myself first (with a hint if you know)")
        return d, n

    def goto(self, x, y, label, heading=None, turn=0, vmax=0.3, refine=False):
        there = where(x, y)
        if there is None:
            raise RuntimeError(f'({x:.2f}, {y:.2f}) is neither inside the shop nor on the patio: not a place I can drive to')
        _, n = self.check()
        here = where(*n['pose'][:2]) or ('outside' if n['pose'][0] > 2.6 else 'inside')
        self.gen += 1
        if here != there:
            # through the yard door first (the planner will not route through it), then the goto
            threading.Thread(target=self.through_door_then, daemon=True,
                             args=(self.gen, 'out' if there == 'outside' else 'in', x, y, label, heading, turn, vmax)).start()
            return {'started': True, 'target': [round(x, 3), round(y, 3)], 'label': label,
                    'note': f'going {"out" if there == "outside" else "in"} through the yard door first (about a minute), '
                            'then on; the watcher will announce arrival or failure'}
        self.robot.post('/api/nav/goto', {'x': x, 'y': y, 'vmax': vmax})
        threading.Thread(target=self.watch, args=(self.gen, x, y, label, heading, turn, refine), daemon=True).start()
        return {'started': True, 'target': [round(x, 3), round(y, 3)], 'label': label,
                'final_heading_deg': None if heading is None else round(math.degrees(heading)),
                'note': 'the watcher will announce arrival or failure'}

    # ── the yard-door routine (pis/LESSONS.md, 'Back in through the yard door', 2026-12-05) ──
    def wait_nav(self, gen, timeout=90):
        t0, moved = time.time(), False
        while time.time() - t0 < timeout and gen == self.gen:
            time.sleep(1.0)
            n = self.robot.nav()
            st = n.get('state')
            moved = moved or st in ('planning', 'driving', 'turning', 'blocked', 'waiting')
            if (moved or time.time() - t0 > 4) and st in ('arrived', 'idle', 'failed'):
                return n
        return None

    def burst(self, vx, vy, secs):
        t0 = time.time()
        try:
            while time.time() - t0 < secs:
                self.robot.post('/api/nav/vel', {'vx': vx, 'vy': vy, 'wz': 0.0})
                time.sleep(0.1)
        finally:
            self.robot.post('/api/nav/vel', {'vx': 0, 'vy': 0, 'wz': 0})

    def doorway(self):
        """The gap ahead from the lidar in the robot's own frame: (left, right, blocked) where left and
        right are the nearest side hits 0.5 to 1.7 m ahead and blocked is a hit in the robot's path."""
        P = self.robot.sensors().get('scan') or []
        side = [py for px, py in P if 0.5 <= px <= 1.7 and 0.27 < abs(py) < 1.0]
        left = min([py for py in side if py > 0], default=None)
        right = max([py for py in side if py < 0], default=None)
        blocked = [round(px, 2) for px, py in P if 0.15 <= px <= 1.9 and abs(py) <= 0.27]
        return left, right, blocked

    def through_door(self, gen, way, turn):
        """Line up, check the gap, one burst through, set the pose on the far side. True if through."""
        (sx, sy), face, far_x = (DOOR_IN, 0.0, 2.95) if way == 'out' else (DOOR_OUT, math.pi, 2.05)
        self.phone.trace('tool', f'door routine ({way}): lining up at ({sx:.2f}, {sy:.2f})', turn)
        for tries in range(3):
            self.robot.post('/api/nav/goto', {'x': sx, 'y': sy, 'vmax': 0.2})
            n = self.wait_nav(gen)
            if n is not None and n.get('state') != 'failed':
                break
            note, pose = (n or {}).get('note', ''), (n or {}).get('pose')
            if pose and math.hypot(pose[0] - sx, pose[1] - sy) < 0.4:
                # close enough: the doorway check below centres on the gap itself (by hand twice on
                # 2026-12-05 the line-up stalled 0.15-0.35 m short, and the rest went fine from there)
                self.phone.trace('tool', f'door routine: stalled {math.hypot(pose[0] - sx, pose[1] - sy):.2f} m from the line-up spot; going on from here', turn)
                break
            # no grip 0.36 m short of the line-up spot on the patio (2026-12-05): face it and go again
            if tries == 2 or not pose or not any(w in note for w in ('grip', 'stuck', 'progress')) or gen != self.gen:
                raise RuntimeError(f'could not line up at the yard door ({note})')
            d = wrap_deg(math.degrees(math.atan2(sy - pose[1], sx - pose[0]) - pose[2]))
            self.phone.trace('tool', f'door routine: {note}; facing the line-up spot ({d:+.0f}°) and trying again', turn)
            if abs(d) > 10:
                self.robot.post('/api/nav/turn', {'deg': d})
                self.settled_pose(2.0)
        self.square_up(gen, sx, sy, face, turn)
        for _ in range(2):                        # centre on the gap the lidar sees
            left, right, blocked = self.doorway()
            if blocked:
                raise RuntimeError(f'something is in the doorway, {min(blocked)} m ahead')
            if left is None or right is None:
                raise RuntimeError(f'I do not see the door jambs where I expect them (left {left}, right {right}): not lined up with the door')
            off = (left + right) / 2
            self.phone.trace('result', f'doorway: left {left:.2f} m, right {right:.2f} m, off centre {off * 100:+.0f} cm', turn)
            if left - right < 0.62:
                raise RuntimeError(f'the gap is only {left - right:.2f} m wide')
            if abs(off) < 0.06:
                break
            self.burst(0.0, 0.15 if off > 0 else -0.15, abs(off) / 0.15)
            time.sleep(1.0)
        if gen != self.gen:
            return False
        d0 = self.robot.drive()
        self.phone.trace('tool', f'door routine ({way}): burst through, 0.3 m/s', turn)
        self.burst(0.3, 0.0, 5.0 if way == 'out' else 4.0)
        time.sleep(1.5)
        d1 = self.robot.drive()
        moved = math.hypot(d1['x'] - d0['x'], d1['y'] - d0['y'])
        if moved < 0.8:
            raise RuntimeError(f'the burst through the door only moved {moved:.2f} m (the guard or something in the way)')
        # the pose on the far side: dead reckoning from the line-up spot along the door's axis
        ex = sx + (moved if way == 'out' else -moved)
        self.robot.post('/api/nav/fit', {'x': round(ex, 3), 'y': sy, 'rot': face})
        self.phone.trace('result', f'door routine ({way}): through, {moved:.2f} m; pose set to ({ex:.2f}, {sy:.2f})', turn)
        time.sleep(2.0)
        return self.check_fit(gen, ex, sy, turn)

    def check_fit(self, gen, x, y, turn, good=0.8):
        """After a dead-reckoned pose: wait for the lidar to fit it. A poor fit: ask the localizer to find
        itself near (x, y) and wait. (2026-12-05: in through the door the dead-reckoned pose fitted at 0.4,
        the navigator drove on it and turned in place for three minutes.)"""
        t0 = time.time()
        while time.time() - t0 < 8 and gen == self.gen:
            loc = self.robot.nav().get('loc') or {}
            if loc.get('known') and (loc.get('score') or 0) >= good and not loc.get('odometry'):
                return True
            time.sleep(1.0)
        self.phone.trace('tool', f"pose does not fit (score {loc.get('score')}); finding myself near ({x:.2f}, {y:.2f})", turn)
        self.robot.post('/api/nav/fit', {'x': round(x, 3), 'y': round(y, 3), 'walk': False})
        t0 = time.time()
        while time.time() - t0 < 30 and gen == self.gen:
            time.sleep(1.5)
            loc = self.robot.nav().get('loc') or {}
            if loc.get('known') and (loc.get('score') or 0) >= good:
                self.phone.trace('result', f"found myself: {loc.get('how')}, score {loc.get('score')}", turn)
                return True
        raise RuntimeError(f"I am through the door but not sure where I am (fit score {loc.get('score')})")

    def through_door_then(self, gen, way, x, y, label, heading, turn, vmax):
        try:
            if not self.through_door(gen, way, turn) or gen != self.gen:
                return
        except Exception as e:
            self.robot.post('/api/nav/stop', {})
            self.phone.trace('error', f'door routine ({way}) failed: {e}', turn)
            self.say(f"I couldn't get {way} through the yard door.", turn)
            return
        self.robot.post('/api/nav/goto', {'x': x, 'y': y, 'vmax': vmax})
        self.watch(gen, x, y, label, heading, turn)

    def watch(self, gen, x, y, label, heading, turn, refine=False, retries=2):
        t0, moved = time.time(), False
        self._note0 = ''
        while time.time() - t0 < 240 and gen == self.gen:
            time.sleep(1.0)
            try:
                n = self.robot.nav()
            except Exception:
                continue
            st, note, pose = n.get('state'), n.get('note') or '', n.get('pose')
            goal = n.get('goal')
            if goal and math.hypot(goal[0] - x, goal[1] - y) > 0.05:
                # somebody else (the page, another agent) gave the robot a new goal: theirs now, say nothing
                self.phone.trace('result', f'stopped watching {label}: the goal was replaced from elsewhere', turn)
                return
            if moved and st == 'idle' and 'stopped' in note and 'stopped' not in self._note0:
                self.phone.trace('result', f'{label}: stopped from elsewhere ({note})', turn)
                return
            moved = moved or st in ('planning', 'driving', 'turning', 'blocked')
            near = pose is not None and math.hypot(pose[0] - x, pose[1] - y) < 0.15
            if st == 'arrived' or (moved and st == 'idle' and near):
                if pose is not None and where(pose[0], pose[1]) != 'inside' and self.outside_fix(gen, turn):
                    pose = self.settled_pose(1.0) or pose
                    if heading is None and math.hypot(pose[0] - x, pose[1] - y) > 0.15:
                        heading = pose[2]             # square_up trims the position too
                if heading is not None and pose is not None:
                    pose = self.square_up(gen, x, y, heading, turn) or pose
                if refine and self.refine_under_camera(gen, x, y, label, turn):
                    return
                self.phone.trace('result', f'arrived at {label}', turn, detail=json.dumps(n))
                self.say(f"I'm at {label}.", turn)
                return
            if (st == 'failed' or 'dropped the goal' in note) and retries > 0 and pose is not None and gen == self.gen \
                    and any(w in note for w in ('grip', 'stuck', 'no progress', 'blocked')):
                # pis/LESSONS.md: on lost grip, face the way to go (all four wheels push) and go again
                retries -= 1
                bearing = math.degrees(math.atan2(y - pose[1], x - pose[0]))
                d = wrap_deg(bearing - math.degrees(pose[2]))
                self.phone.trace('tool', f'watcher: {note}; facing the goal ({d:+.0f}°) and trying again', turn)
                try:
                    if abs(d) > 10:
                        self.robot.post('/api/nav/turn', {'deg': d})
                        self.settled_pose(2.0)
                    self.robot.post('/api/nav/goto', {'x': x, 'y': y, 'vmax': 0.25})
                except Exception as e:
                    self.phone.trace('error', f'retry failed to start: {e}', turn)
                moved, t0 = False, time.time()
                continue
            if st == 'failed' or 'dropped the goal' in note:
                self.phone.trace('error', f'could not get to {label}: {note}', turn, detail=json.dumps(n))
                self.say(f"I couldn't get to {label}.", turn)
                return
            if moved and st == 'idle' and not near:
                self.phone.trace('result', f'stopped before {label}: {note}', turn, detail=json.dumps(n))
                return
        if gen == self.gen:
            self.phone.trace('error', f'gave up watching the drive to {label} after 4 minutes', turn)
            self.say(f"I couldn't get to {label}.", turn)

    # Outside, the sensor API corrects the pose along the patio from Eric's wall tags whenever the forward
    # camera sees one (2 and 3 on the shop's north wall facing north, 4 on the brown cabinet facing east).
    WALL_TAGS = {2: (2.667, -0.765, 0.0), 3: (2.667, 2.029, 0.0), 4: (2.667, 10.640, -math.pi / 2)}

    def outside_fix(self, gen, turn, fresh_s=30.0):
        """On the patio: make sure the pose has had a wall-tag fix lately; if not, turn to look at the
        nearest tag that faces this way and wait for one. True if a fix was applied."""
        n = self.robot.nav()
        tf, pose = n.get('tag_fix') or {}, n.get('pose')
        if tf.get('applied') and time.time() - tf.get('t', 0) < fresh_s:
            return True
        if not pose:
            return False
        best = None
        for tid, (tx, ty, face) in self.WALL_TAGS.items():
            dx, dy = pose[0] - tx, pose[1] - ty
            r = math.hypot(dx, dy)
            # in front of the tag (within 60 degrees of its facing) and in range
            if 0.7 < r < 4.2 and math.cos(math.atan2(dy, dx) - face) > 0.5 and (best is None or r < best[1]):
                best = (tid, r, math.atan2(ty - pose[1], tx - pose[0]))
        if best is None:
            self.phone.trace('result', 'tag fix: no wall tag in view range from here', turn)
            return False
        tid, r, bearing = best
        d = wrap_deg(math.degrees(bearing - pose[2]))
        self.phone.trace('tool', f'tag fix: turning {d:+.0f}° to look at tag {tid} ({r:.1f} m)', turn)
        t_ask = time.time()
        if abs(d) > 5:
            self.robot.post('/api/nav/turn', {'deg': d})
            self.settled_pose(2.0)
        while time.time() - t_ask < 15 and gen == self.gen:
            tf = self.robot.nav().get('tag_fix') or {}
            if tf.get('applied') and tf.get('t', 0) > t_ask:
                self.phone.trace('result', f"tag fix: tag {tf.get('tag')} at {tf.get('range_m')} m moved the pose {tf.get('off_m')}", turn)
                return True
            time.sleep(1.0)
        self.phone.trace('result', f"tag fix: no fix from tag {tid} ({tf.get('why') or tf.get('error') or 'not seen'})", turn)
        return False

    def settled_pose(self, wait=1.5):
        """The navigator's pose once a move has finished: it runs seconds behind on vidar, so wait until
        the state is not moving and two reads agree."""
        t0, last = time.time(), None
        time.sleep(wait)
        while time.time() - t0 < 20:
            n = self.robot.nav()
            p = n.get('pose')
            if n.get('state') not in ('turning', 'driving', 'planning') and p and last and \
                    math.hypot(p[0] - last[0], p[1] - last[1]) < 0.01 and abs(wrap_deg(math.degrees(p[2] - last[2]))) < 1.5:
                return p
            last = p
            time.sleep(1.0)
        return last

    def square_up(self, gen, x, y, heading, turn):
        """At the goal: trim the position once if it is over 10 cm out, then turn to the heading,
        checking after each turn (up to three) until within 8 degrees."""
        p = self.settled_pose()
        if p and math.hypot(p[0] - x, p[1] - y) > 0.10 and gen == self.gen:
            self.phone.trace('tool', f'watcher: {math.hypot(p[0] - x, p[1] - y) * 100:.0f} cm out; trimming', turn)
            self.robot.post('/api/nav/goto', {'x': x, 'y': y, 'vmax': 0.15})
            p = self.settled_pose(3.0)
        for _ in range(3):
            if not p or gen != self.gen:
                return p
            d = wrap_deg(math.degrees(heading - p[2]))
            if abs(d) <= 8:           # 6 dithered +12, -12, +13 (2026-12-05)
                return p
            self.phone.trace('tool', f'watcher: turn {d:+.0f}° to face the right way', turn)
            try:
                self.robot.post('/api/nav/turn', {'deg': d})
            except Exception as e:
                self.phone.trace('error', f'turn failed: {e}', turn)
                return p
            p = self.settled_pose(2.0)
        return p

    def refine_under_camera(self, gen, x, y, label, turn):
        """Arrived by the navigator's own pose: check with AprilCam, correct the pose, trim once.
        Returns True when it has made the announcement itself."""
        time.sleep(1.5)
        try:
            s = self.aprilcam()
        except Exception as e:
            s = {'sees_robot': False, 'error': str(e)}
        if not s.get('sees_robot'):
            self.phone.trace('result', f'at {label} by my own pose; AprilCam does not see the tag', turn, detail=json.dumps(s))
            self.say(f"I'm at {label}, but the camera doesn't see me.", turn)
            return True
        off = math.hypot(s['x'] - x, s['y'] - y)
        self.phone.trace('result', f'AprilCam sees me {off * 100:.0f} cm from {label}', turn, detail=json.dumps(s))
        if off < 0.06:
            self.say(f"I'm {label}.", turn)
            return True
        try:
            self.robot.post('/api/nav/fit', {'x': s['x'], 'y': s['y'], 'rot': s['heading_rad']})
            self.phone.trace('tool', 'pose set from AprilCam; trimming to the spot', turn)
            time.sleep(1.0)
            if gen != self.gen:
                return True
            self.robot.post('/api/nav/goto', {'x': x, 'y': y, 'vmax': 0.15})
        except Exception as e:
            self.phone.trace('error', f'trim failed: {e}', turn)
            self.say(f"I'm near {label}.", turn)
            return True
        self.gen += 1
        threading.Thread(target=self.watch, args=(self.gen, x, y, label, None, turn, False), daemon=True).start()
        return True

    def go_under_camera(self, cam, turn, clear_m=0.55, reach_m=0.6):
        """The floor under an overhead camera: (cx, cy) itself if nothing is near it, else the nearest
        point within reach_m of it that is clear_m from everything the lidar and depth camera see now
        (the camera sees a patch of floor, not a point). AprilCam checks the result on arrival."""
        cx, cy, _ = CAMERAS[cam]
        n = json.loads(http('GET', f'{self.robot.url}/api/nav')[0])
        cells = (n.get('lidar') or []) + (n.get('depth') or [])
        def clearance(x, y):
            return min((math.hypot(x - c[0], y - c[1]) for c in cells), default=9.0)
        cands = [(cx, cy)] + [(cx + r * math.cos(a), cy + r * math.sin(a))
                              for r in (0.1, 0.2, 0.3, 0.4, 0.5, reach_m) for a in [k * math.pi / 8 for k in range(16)]]
        best = next(((x, y) for x, y in cands if clearance(x, y) >= clear_m), None)
        if best is None:
            raise RuntimeError(f'something is within {clear_m} m of every spot up to {reach_m} m from under camera {cam}: '
                               'the area under the camera is occupied (a person, or things on the floor)')
        off = math.hypot(best[0] - cx, best[1] - cy)
        label = f'under camera {cam}'
        if off > 0.01:
            self.phone.trace('tool', f'the spot right under camera {cam} is crowded; going {off * 100:.0f} cm off it, '
                             f'to ({best[0]:.2f}, {best[1]:.2f})', turn,
                             detail=f'nearest thing seen: {clearance(cx, cy):.2f} m from the spot; want {clear_m} m')
        r = self.goto(best[0], best[1], label, None, turn, refine=True)
        r['offset_from_spot_m'] = round(off, 2)
        return r

    def go_to_tag(self, tag, distance_m, turn):
        distance_m = min(2.0, max(0.5, distance_m))
        if tag in WALL_TAGS:
            x, y, facing, where = WALL_TAGS[tag]
            if facing is None:      # tag 6: east or west (not recorded), stand east; tag 2: on the box, faces north;
                facing = {2: 'N', 4: 'E'}.get(tag, 'E')   # tag 4: on the brown cabinet at the patio's west end, faces east
            fx, fy = FACING[facing]
            sx, sy = x + fx * distance_m, y + fy * distance_m
            heading = math.atan2(-fy, -fx)      # face back at the tag
            return self.goto(sx, sy, f'tag {tag}', heading, turn)
        if tag in CEILING_TAGS:
            x, y = CEILING_TAGS[tag]
            return self.goto(x, y, f'under ceiling tag {tag}', None, turn)
        raise RuntimeError(f'no tag {tag}; wall tags {sorted(WALL_TAGS)}, ceiling tags {sorted(CEILING_TAGS)}')

    def see_tags(self):
        """Wall tags (25h9) the forward camera sees right now, with their shop positions."""
        r = self.robot.get('/api/tags/see')
        for t in r.get('tags', []):
            t['known'] = t['id'] in WALL_TAGS
            if 'facing_deg' in t:
                t['facing'] = compass(t['facing_deg'])
        return r

    def survey_tag(self, tag, turn):
        """Measure a tag in view from several frames while standing still and add it to the map."""
        n = self.robot.nav()
        if n.get('state') in ('driving', 'turning', 'planning'):
            raise RuntimeError('I am moving: stop first, then survey')
        loc = n.get('loc') or {}
        seen = []
        for _ in range(6):
            for t in self.robot.get('/api/tags/see').get('tags', []):
                if t['id'] == tag and 'shop' in t:
                    seen.append(t)
            time.sleep(0.5)
        seen = [t for t in seen if 0.4 <= t['range_m'] <= 3.5]          # far: too small to place well
        if len(seen) < 3:
            raise RuntimeError(f'tag {tag} is not in view between 0.4 and 3.5 m (seen in {len(seen)} of 6 frames); face it from 1 to 3 m away')
        xs = sorted(t['shop'][0] for t in seen); ys = sorted(t['shop'][1] for t in seen)
        x, y = xs[len(xs) // 2], ys[len(ys) // 2]
        fd = math.degrees(math.atan2(sum(math.sin(math.radians(t['facing_deg'])) for t in seen),
                                     sum(math.cos(math.radians(t['facing_deg'])) for t in seen)))
        rng = sum(t['range_m'] for t in seen) / len(seen)
        w = where(x, y) or 'neither inside nor on the patio'
        entry = {'x': round(x, 3), 'y': round(y, 3), 'facing': compass(fd), 'facing_deg': round(fd, 1),
                 'where': f'{w}: surveyed by the robot {time.strftime("%Y-%m-%d")} from {rng:.1f} m, pose score {loc.get("score")}',
                 'height_m': round(sum(t['base'][2] for t in seen) / len(seen), 2), 'frames': len(seen)}
        try:
            data = json.load(open(SURVEYED_FILE))
        except (OSError, ValueError):
            data = {}
        old = data.get(str(tag)) or (WALL_TAGS.get(tag) and {'x': WALL_TAGS[tag][0], 'y': WALL_TAGS[tag][1]})
        data[str(tag)] = entry
        with open(SURVEYED_FILE + '.tmp', 'w') as f:
            json.dump(data, f, indent=1)
        os.replace(SURVEYED_FILE + '.tmp', SURVEYED_FILE)
        WALL_TAGS[tag] = (entry['x'], entry['y'], entry['facing'], entry['where'])
        self.phone.trace('result', f"tag {tag} added to the map at ({x:.2f}, {y:.2f}) facing {entry['facing']} ({fd:.0f}°)"
                         + (f"; was at ({old['x']:.2f}, {old['y']:.2f})" if old else ''), turn, detail=json.dumps(entry))
        return dict(entry, tag=tag, replaced=old)

    def nudge(self, vx, vy, wz_deg, secs):
        self.check(need_pose=False)
        vx, vy = (max(-0.25, min(0.25, v)) for v in (vx, vy))
        wz = math.radians(max(-45.0, min(45.0, wz_deg)))
        secs = max(0.2, min(3.0, secs))
        self.gen += 1                          # a nudge replaces any watched goto
        t0 = time.time()
        try:
            while time.time() - t0 < secs:
                self.robot.post('/api/nav/vel', {'vx': vx, 'vy': vy, 'wz': wz})
                time.sleep(0.1)
        finally:
            self.robot.post('/api/nav/vel', {'vx': 0, 'vy': 0, 'wz': 0})
        return {'done': True, 'seconds': round(time.time() - t0, 1)}

    def stop(self):
        self.gen += 1
        return {'stopped': True, 'nav_state': self.robot.post('/api/nav/stop', {}).get('state')}


class Agent:
    def __init__(self, a):
        self.a = a
        self.log = Log(a.log_file)
        load_surveyed()
        self.dev = DevNotes(os.path.join(os.path.dirname(a.log_file), 'dev.jsonl') if a.log_file else '')
        self.phone = Phone(a.phone, a.name, self.log, a.phone_alt)
        self.phone.dev = self.dev
        self.robot = Robot(a.robot)
        self.driver = Driver(self.robot, self.phone)
        self.client = anthropic.Anthropic(timeout=40.0)
        self.messages = []
        self.work = collections.deque()
        self.busy = False
        self.calls = 0
        self.answers = {}            # turn -> {'reply', 'done'}: for GET /answer
        self.typed_turn = 100000     # turns of typed asks (POST /ask), apart from the phone's
        self.driver.aprilcam = self.aprilcam_robot

    # ── tools ──
    def run_tool(self, name, args, turn):
        r, d = self.robot, self.driver
        if name == 'get_drive_status':
            return r.drive()
        if name == 'get_sensor_state':
            return r.sensors()
        if name == 'get_nav_state':
            return r.nav()
        if name == 'list_places':
            return {'wall_tags': {str(k): {'x': v[0], 'y': v[1], 'facing': v[2], 'where': v[3]} for k, v in WALL_TAGS.items()},
                    'ceiling_tags': {str(k): {'x': v[0], 'y': v[1]} for k, v in CEILING_TAGS.items()},
                    'cameras': {k: {'x': v[0], 'y': v[1], 'what': v[2]} for k, v in CAMERAS.items()}}
        if name == 'go_to_tag':
            return d.go_to_tag(int(args['tag']), float(args['distance_m']), turn)
        if name == 'go_under_camera':
            cam = str(args['camera']).strip().lower().replace('camera', '').strip()
            if cam not in CAMERAS:
                raise RuntimeError(f'no camera "{args["camera"]}" with a known place; known: {sorted(CAMERAS)}')
            return d.go_under_camera(cam, turn)
        if name == 'go_to_point':
            h = args.get('heading_deg')
            return d.goto(float(args['x']), float(args['y']), args.get('label') or 'the point',
                          None if h is None else math.radians(h), turn)
        if name == 'turn':
            d.check()
            return r.post('/api/nav/turn', {'deg': max(-360.0, min(360.0, float(args['degrees'])))})
        if name == 'nudge':
            return d.nudge(float(args['forward_m_s']), float(args['left_m_s']), float(args['turn_left_deg_s']), float(args['seconds']))
        if name == 'find_myself':
            d.check(need_pose=False)
            body = {} if args.get('hint_x') is None or args.get('hint_y') is None else {'x': args['hint_x'], 'y': args['hint_y']}
            n = r.post('/api/nav/fit', body)
            return {'started': True, 'walking': not body, 'nav_state': n.get('state'), 'note': n.get('note')}
        if name == 'where_does_aprilcam_see_me':
            return self.aprilcam_view()
        if name == 'look':
            return self.look(str(args['camera']))
        if name == 'list_cameras':
            return json.loads(http('GET', f'{self.a.aprilcam}/cameras', timeout=20)[0])
        if name == 'set_pose_from_aprilcam':
            return self.pose_from_aprilcam()
        if name == 'start_tour':
            d.check()
            d.gen += 1
            n = r.post('/api/nav/tour', {'loop': True, 'vmax': 0.3})
            return {'started': True, 'nav_state': n.get('state')}
        if name == 'see_tags':
            return self.driver.see_tags()
        if name == 'survey_tag':
            return self.driver.survey_tag(int(args['tag']), turn)
        if name == 'tell_developer':
            e = self.dev.add('note', str(args.get('problem', ''))[:500], turn, str(args.get('details', ''))[:4000])
            return {'sent': True, 'id': e['id']}
        if name == 'run_shell':
            return self.run_shell(str(args['host']), str(args['command']), float(args.get('timeout_s') or 30))
        if name == 'stop_robot':
            return d.stop()
        if name == 'show_on_phone':
            self.phone.show(args['text'])
            return {'shown': True}
        raise ValueError(f'unknown tool {name}')

    # Never run, whoever asks: these wreck a Pi beyond what a reboot or the coding agent can fix.
    SHELL_NEVER = re.compile(r'\brm\s+-[a-z]*r[a-z]*f?[a-z]*\s+(--no-preserve-root\s+)?/(\s|\*|$)|\bmkfs|\bdd\b[^|]*\bof=/dev/(sd|mmcblk|nvme)'
                             r'|>\s*/dev/(sd|mmcblk|nvme)|\bwipefs|\bfdisk|\bparted|:\(\)\s*\{')

    def run_shell(self, host, command, timeout_s):
        if host not in ('heimdall', 'thor', 'vidar'):
            raise ValueError(f'unknown host {host}; heimdall, thor or vidar')
        if self.SHELL_NEVER.search(command):
            raise PermissionError('refused: that command could destroy the Pi\'s disk or filesystem')
        timeout_s = max(1.0, min(300.0, timeout_s))
        local = host == socket.gethostname().split('.')[0]
        argv = (['bash', '-lc', command] if local else
                ['ssh', '-F', self.a.ssh_config, host, 'bash -lc ' + shlex.quote(command)])
        t0 = time.time()
        try:
            p = subprocess.run(argv, stdin=subprocess.DEVNULL, capture_output=True, timeout=timeout_s)
            code, out = p.returncode, (p.stdout + (b'\n[stderr]\n' + p.stderr if p.stderr.strip() else b''))
        except subprocess.TimeoutExpired as e:
            code, out = None, (e.stdout or b'') + f'\n[timed out after {timeout_s:.0f} s; killed]'.encode()
        out = out.decode('utf-8', 'replace')
        if code == 255 and not local and 'ssh:' in out:
            out += '\n[ssh itself failed: the Pi may be off or unreachable on the wired network]'
        return {'host': host, 'exit_code': code, 'seconds': round(time.time() - t0, 1),
                'output': out if len(out) <= 8000 else '[... cut ...]\n' + out[-8000:]}

    # ── one utterance ──
    def answer(self, turn, text, speak=True, typed=False):
        p = self.phone
        notes = ''.join(f'[from the coding agent, about note {r.get("reply_to")}] {r["text"]}\n' for r in self.dev.take_replies())
        self.messages.append({'role': 'user', 'content': notes + f'[{"typed" if typed else "heard"}, turn {turn}] {text}'})
        spoken = []
        for step in range(1, self.a.max_steps + 1):
            t0 = time.time()
            try:
                resp = self.client.beta.messages.create(
                    model=MODEL, max_tokens=4000,
                    thinking={'type': 'adaptive', 'display': 'summarized'},
                    output_config={'effort': self.a.effort},
                    system=SYSTEM, tools=TOOLS, messages=self.messages,
                    cache_control={'type': 'ephemeral'},
                    betas=['server-side-fallback-2026-07-01'], fallbacks='default')
            except anthropic.AuthenticationError:
                return self.fail(turn, 'API key rejected (401)', "My brain's key was rejected.")
            except anthropic.RateLimitError:
                return self.fail(turn, 'rate limited after retries', "I'm being rate limited. Try again in a minute.")
            except anthropic.APIStatusError as e:
                return self.fail(turn, f'API error {e.status_code}: {e.message}', 'My brain returned an error.')
            except anthropic.APIConnectionError as e:
                return self.fail(turn, f'no connection to the API: {e}', "I can't reach my brain on the internet.")
            self.calls += 1
            self.messages.append({'role': 'assistant', 'content': resp.content})   # unchanged: keeps thinking valid
            u = resp.usage
            p.trace('llm', f'call {step}: {time.time() - t0:.1f} s, stop {resp.stop_reason}', turn,
                    detail=f'{resp.model}, effort {self.a.effort}; input {u.input_tokens} '
                           f'(cache read {u.cache_read_input_tokens or 0}), output {u.output_tokens} tokens')
            results = []
            for b in resp.content:
                if b.type == 'thinking' and b.thinking.strip():
                    p.trace('think', b.thinking.strip(), turn)
                elif b.type == 'text' and b.text.strip():
                    spoken.append(b.text.strip())
                elif b.type == 'tool_use':
                    p.trace('tool', f'{b.name}({json.dumps(b.input) if b.input else ""})', turn)
                    t1 = time.time()
                    try:
                        r = self.run_tool(b.name, b.input, turn)
                        if isinstance(r, Image):
                            p.trace('result', f'{b.name}: a picture, {len(r.jpeg) // 1024} kB, in {(time.time() - t1) * 1000:.0f} ms', turn, detail=r.what)
                            results.append({'type': 'tool_result', 'tool_use_id': b.id, 'content': [
                                {'type': 'image', 'source': {'type': 'base64', 'media_type': 'image/jpeg',
                                                             'data': base64.b64encode(r.jpeg).decode()}},
                                {'type': 'text', 'text': r.what}]})
                            continue
                        body = json.dumps(r)
                        p.trace('result', f'{b.name}: ok in {(time.time() - t1) * 1000:.0f} ms', turn, detail=body[:2000])
                        results.append({'type': 'tool_result', 'tool_use_id': b.id, 'content': body})
                    except Exception as e:
                        msg = f'{type(e).__name__}: {e}'
                        p.trace('error', f'{b.name}: {msg}', turn)
                        results.append({'type': 'tool_result', 'tool_use_id': b.id, 'content': msg, 'is_error': True})
            if resp.stop_reason == 'refusal':
                return self.fail(turn, f'refused ({getattr(resp.stop_details, "category", None)})', "I can't help with that one.")
            if resp.stop_reason == 'tool_use':
                self.messages.append({'role': 'user', 'content': results})
                continue
            if resp.stop_reason == 'pause_turn':
                continue
            break
        else:
            spoken.append('That took too many steps.')
        reply = (spoken[-1] if spoken else '').strip()
        if reply.startswith('(') and reply.endswith(')'):
            reply = ''                      # a stage direction such as "(not speaking)" is not speech
        self.answers[turn] = {'turn': turn, 'reply': reply, 'done': time.time()}
        if not reply:
            p.trace('quiet', 'no reply: not addressed to me', turn)
        elif speak:
            p.say(reply, turn)
        else:
            p.trace('reply', reply, turn)

    # ── AprilCam, asked directly (pis/voice_agent/aprilcam_look.py serve, on this Pi) ──
    def aprilcam_robot(self):
        return json.loads(http('GET', f'{self.a.aprilcam}/robot?daemon=buzzkill&camera=7&tag=62', timeout=10)[0])

    def aprilcam_view(self):
        s = self.aprilcam_robot()
        if s.get('sees_robot'):
            s['heading_deg'] = round(math.degrees(s['heading_rad']))
        return s

    def pose_from_aprilcam(self):
        s = self.aprilcam_robot()
        if not s.get('sees_robot'):
            raise RuntimeError('AprilCam does not see the robot now (camera 7 sees only the middle of the shop, around (0, 0))')
        n = self.robot.post('/api/nav/fit', {'x': s['x'], 'y': s['y'], 'rot': s['heading_rad']})
        return {'pose_set': [s['x'], s['y'], round(math.degrees(s['heading_rad']))], 'nav_state': n.get('state')}

    def look(self, camera):
        c = camera.strip().lower()
        if c in ('robot', 'front', 'mine', 'own'):
            raw, _ = http('GET', f'{self.robot.url}/api/frame/color.jpg', timeout=6)
            what = "the robot's own forward colour camera"
        else:
            parts = c.replace('overhead', 'buzzkill').replace('camera', '').split()
            dn, cam = (parts[0], parts[1]) if len(parts) >= 2 else ('buzzkill', parts[0] if parts else '7')
            raw, _ = http('GET', f'{self.a.aprilcam}/frame.jpg?daemon={dn}&camera={cam}', timeout=20)
            what = f'AprilCam {dn} camera {cam}' + (' (overhead, the middle of the shop; up in the picture is not north: '
                                                    'compare with where_does_aprilcam_see_me)' if cam == '7' else '')
        return Image(raw, what)

    def fail(self, turn, why, spoken):
        self.phone.trace('error', why, turn)
        self.answers[turn] = {'turn': turn, 'reply': spoken, 'error': why, 'done': time.time()}
        self.phone.say(spoken, turn)
        self.messages = []       # nothing valid to continue from

    # ── loops ──
    def poll_loop(self):
        p, since = self.phone, None
        while True:
            try:
                if since is None or p.last_event() < since:     # first contact, or the app restarted (ids start again)
                    since = 0 if since is not None else p.last_event()
                for e in p.events(since):
                    since = max(since, e['id'])
                    self.log.add(e)
                    if e['kind'] == 'session' and e['text'].startswith('started'):
                        if self.messages:
                            self.messages = []          # a new conversation for each "Hey Golem"
                    elif e['kind'] == 'handoff':
                        self.work.append((e['turn'], e['text'], True, False))
            except (urllib.error.URLError, OSError, ValueError) as e:
                if p.ok:
                    print(f'phone at {p.url}: {e}', file=sys.stderr)
                p.ok = False
                time.sleep(2)
            time.sleep(self.a.poll_s)

    def work_loop(self):
        while True:
            if not self.work:
                time.sleep(0.1)
                continue
            turn, text, speak, typed = self.work.popleft()
            self.busy = True
            print(f'turn {turn}: {text}', flush=True)
            try:
                if typed:
                    self.phone.trace('typed', text, turn)
                self.answer(turn, text, speak, typed)
            except Exception as e:
                self.fail(turn, f'agent crashed: {type(e).__name__}: {e}', 'Something went wrong in my head.')
            finally:
                self.busy = False

    def status(self):
        return {'agent': self.a.name, 'model': MODEL, 'effort': self.a.effort, 'phone': self.phone.using,
                'phone_ok': self.phone.ok, 'phone_seen_s': round(time.time() - self.phone.seen_at, 1) if self.phone.seen_at else None,
                'robot': self.robot.url, 'busy': self.busy, 'queued': len(self.work),
                'conversation_messages': len(self.messages), 'model_calls': self.calls, 'log_seq': self.log.seq,
                'aprilcam': self.a.aprilcam}

    def serve(self, host, port):
        agent = self

        class H(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def send(self, code, obj):
                b = json.dumps(obj).encode()
                self.send_response(code)
                self.send_header('Content-Type', 'application/json')
                self.send_header('Cache-Control', 'no-store')
                self.send_header('Content-Length', str(len(b)))
                self.end_headers()
                self.wfile.write(b)

            def do_GET(self):
                path, _, q = self.path.partition('?')
                args = dict(kv.split('=', 1) for kv in q.split('&') if '=' in kv)
                if path in ('/events', '/voice/events'):
                    self.send(200, {'events': agent.log.since(int(args.get('since', 0) or 0)), 'status': agent.status()})
                elif path in ('/status', '/voice/status', '/'):
                    self.send(200, agent.status())
                elif path in ('/dev', '/voice/dev'):
                    self.send(200, {'notes': agent.dev.since(int(args.get('since', 0) or 0))})
                elif path in ('/answer', '/voice/answer'):
                    a = agent.answers.get(int(args.get('turn', -1)))
                    self.send(200, a or {'turn': int(args.get('turn', -1)), 'pending': True, 'busy': agent.busy})
                else:
                    self.send(404, {'error': 'not found'})

            def do_POST(self):
                n = int(self.headers.get('Content-Length', 0))
                body = json.loads(self.rfile.read(n) or b'{}') if n else {}
                if self.path in ('/ask', '/voice/ask') and body.get('text'):
                    # Another agent gives an instruction in words, as a person would by voice.
                    agent.typed_turn += 1
                    t = agent.typed_turn
                    if not body.get('speak', False):
                        agent.driver.quiet_turns.add(t)
                    agent.work.append((t, str(body['text']), bool(body.get('speak', False)), True))
                    self.send(200, {'ok': True, 'turn': t, 'queued': len(agent.work)})
                elif self.path in ('/dev', '/voice/dev') and body.get('text'):
                    e = agent.dev.add('reply', str(body['text'])[:4000], reply_to=body.get('reply_to'))
                    self.send(200, {'ok': True, 'id': e['id']})
                elif self.path in ('/hello', '/voice/hello') and body.get('url'):
                    url = body['url'].rstrip('/')
                    if url not in (agent.phone.alt, agent.phone.url):
                        print(f'phone says it is at {url} (the fallback way to it)', flush=True)
                        agent.phone.alt = url
                    self.send(200, {'ok': True, 'agent': agent.a.name})
                else:
                    self.send(404, {'error': 'not found'})

        srv = ThreadingHTTPServer((host, port), H)
        srv.daemon_threads = True
        threading.Thread(target=srv.serve_forever, daemon=True).start()

    def run(self):
        if self.a.listen:
            host, port = self.a.listen.rsplit(':', 1)
            self.serve(host, int(port))
        threading.Thread(target=self.poll_loop, daemon=True).start()
        print(f'voice agent “{self.a.name}”: phone {self.phone.url}, robot {self.robot.url}, {MODEL} effort {self.a.effort}'
              + (f', log at http://{self.a.listen}/events' if self.a.listen else ''), flush=True)
        self.work_loop()


def load_key():
    if os.environ.get('ANTHROPIC_API_KEY'):
        return
    for env in (HERE.parents[1] / '.env', pathlib.Path('/etc/xdrive_voice.env')):
        if env.exists():
            for line in env.read_text().splitlines():
                line = line.strip().removeprefix('export ').strip()
                if line.startswith('ANTHROPIC_API_KEY='):
                    os.environ['ANTHROPIC_API_KEY'] = line.split('=', 1)[1].strip().strip('"\'')
                    return


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--phone', default='http://localhost:8090', help="the phone's audio API (the phone's hello updates it)")
    ap.add_argument('--phone-alt', default='', help="the phone's other address (Wi-Fi), tried when --phone fails")
    ap.add_argument('--robot', default='http://192.168.4.100', help="Golem's web page")
    ap.add_argument('--name', default='claude', help='shown in the logs')
    ap.add_argument('--listen', default='', help='HOST:PORT to serve the log for the web page (heimdall: 127.0.0.1:8095)')
    ap.add_argument('--log-file', default='', help='also append the log here (JSON lines)')
    ap.add_argument('--effort', default='low', choices=['low', 'medium', 'high'], help='low = quick spoken answers')
    ap.add_argument('--ssh-config', default='/opt/xdrive_voice/ssh/config', help="run_shell's ssh config (role xdrive_voice)")
    ap.add_argument('--max-steps', type=int, default=16, help='model calls per utterance')
    ap.add_argument('--aprilcam', default='http://127.0.0.1:8099', help='aprilcam_look.py serve (AprilCam, asked directly)')
    ap.add_argument('--poll-s', type=float, default=0.4)
    ap.add_argument('--ask', help='answer this one utterance (turn 0) and exit')
    a = ap.parse_args()
    load_key()
    agent = Agent(a)
    if a.ask:
        agent.answer(0, a.ask)
    else:
        agent.run()


if __name__ == '__main__':
    main()
