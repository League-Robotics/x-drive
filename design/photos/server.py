#!/usr/bin/env python3
"""Tiny phone-camera upload server.

Run:  python3 design/photos/server.py [port]
Then open http://<this-computer's-LAN-IP>:<port>/ on your phone.
Photos are saved into this directory (design/photos/).
"""
import datetime
import json
import os
import re
import socket
import sys
from http.server import HTTPServer, BaseHTTPRequestHandler
from urllib.parse import quote, unquote

PHOTO_DIR = os.path.dirname(os.path.abspath(__file__))
PORT = int(sys.argv[1]) if len(sys.argv) > 1 else 8765
IMAGE_EXT = {".jpg", ".jpeg", ".png", ".heic", ".heif", ".webp"}
MAX_BYTES = 50 * 1024 * 1024

PAGE = """<!doctype html>
<html lang="en"><head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>X-Drive Photos</title>
<style>
  :root { color-scheme: light dark; --accent: #2b7cff; }
  body { font-family: -apple-system, system-ui, sans-serif; margin: 0; padding: 16px; }
  .top { display: flex; align-items: center; justify-content: space-between; gap: 12px; margin-bottom: 12px; }
  h1 { font-size: 1.3rem; margin: 0; }
  #qrbtn { display: flex; align-items: center; gap: 6px; padding: 8px 12px; font-size: .95rem;
           border: 1px solid #888; border-radius: 8px; background: none; color: inherit; cursor: pointer; }
  #qrbtn svg { width: 18px; height: 18px; }
  #qr { position: fixed; inset: 0; background: rgba(0,0,0,.75); display: none; z-index: 10;
        flex-direction: column; align-items: center; justify-content: center; gap: 14px; padding: 16px; }
  #qr.open { display: flex; }
  #qr img { width: min(80vw, 70vh, 420px); border-radius: 12px; background: #fff; }
  #qr a { color: #fff; font-size: 1.1rem; word-break: break-all; text-align: center; }
  #qr small { color: #ccc; }
  .btn { display: block; width: 100%; padding: 18px; font-size: 1.2rem; border: 0;
         border-radius: 12px; background: var(--accent); color: #fff; text-align: center;
         margin-bottom: 10px; cursor: pointer; }
  .btn.alt { background: #666; }
  input[type=file] { display: none; }
  label.note { display: block; margin: 6px 0 4px; font-size: .9rem; opacity: .8; }
  input[type=text] { width: 100%; box-sizing: border-box; padding: 12px; font-size: 1rem;
                     border-radius: 8px; border: 1px solid #888; margin-bottom: 12px; }
  #status { min-height: 1.4em; margin: 8px 0 16px; font-weight: 600; }
  .grid { display: grid; grid-template-columns: repeat(auto-fill, minmax(100px, 1fr)); gap: 8px; }
  .grid a { display: block; }
  .grid img { width: 100%; aspect-ratio: 1; object-fit: cover; border-radius: 8px; }
  .grid span { display: block; font-size: .7rem; word-break: break-all; opacity: .7; }
</style></head><body>
<div class="top"><h1>X-Drive part photos</h1>
<button id="qrbtn" type="button" title="Show a QR code to open this page on your phone"><svg viewBox="0 0 9 9" fill="currentColor"><path d="M0 0h4v4H0zM1 1v2h2V1zM5 0h4v4H5zM6 1v2h2V1zM0 5h4v4H0zM1 6v2h2V6zM5 5h2v2H5zM7 7h2v2H7z"/></svg>QR code</button></div>
<div id="qr"><img alt="QR code for this page" src="/qr.svg">
<a href="__URL__">__URL__</a><small>Scan with your phone (same Wi-Fi). Tap anywhere to close.</small></div>
<label class="note" for="prefix">File prefix — groups photos together (e.g. "motor-mount")</label>
<input type="text" id="prefix" placeholder="prefix" autocomplete="off">
<label class="note" for="name">Optional label (e.g. "motor-mount-top")</label>
<input type="text" id="name" placeholder="label" autocomplete="off">
<label class="btn" for="cam">📷 Take photo</label>
<input type="file" id="cam" accept="image/*" capture="environment">
<label class="btn alt" for="lib">🖼 Upload from library</label>
<input type="file" id="lib" accept="image/*" multiple>
<div id="status"></div>
<div class="grid" id="grid"></div>
<script>
const status = document.getElementById('status');
const qr = document.getElementById('qr');
document.getElementById('qrbtn').addEventListener('click', () => qr.classList.add('open'));
qr.addEventListener('click', e => { if (e.target.tagName !== 'A') qr.classList.remove('open'); });
document.addEventListener('keydown', e => { if (e.key === 'Escape') qr.classList.remove('open'); });
const prefixEl = document.getElementById('prefix');
try { prefixEl.value = localStorage.getItem('prefix') || ''; } catch (e) {}
prefixEl.addEventListener('input', () => {
  try { localStorage.setItem('prefix', prefixEl.value); } catch (e) {}
});
async function upload(files) {
  const label = document.getElementById('name').value.trim();
  const prefix = prefixEl.value.trim();
  for (const [i, f] of [...files].entries()) {
    status.textContent = `Uploading ${i + 1}/${files.length}…`;
    try {
      const r = await fetch('/upload', { method: 'POST', body: f, headers: {
        'X-Filename': encodeURIComponent(f.name || 'photo.jpg'),
        'X-Label': encodeURIComponent(label),
        'X-Prefix': encodeURIComponent(prefix),
        'Content-Type': f.type || 'application/octet-stream' } });
      if (!r.ok) throw new Error(await r.text());
      const j = await r.json();
      status.textContent = `Saved ${j.saved}`;
    } catch (e) { status.textContent = 'Upload failed: ' + e.message; return; }
  }
  refresh();
}
for (const id of ['cam', 'lib']) {
  const el = document.getElementById(id);
  el.addEventListener('change', () => { if (el.files.length) upload(el.files); el.value = ''; });
}
async function refresh() {
  const list = await (await fetch('/list')).json();
  document.getElementById('grid').innerHTML = list.map(n =>
    `<a href="/photo/${encodeURIComponent(n)}" target="_blank"><img loading="lazy" src="/photo/${encodeURIComponent(n)}"><span>${n}</span></a>`).join('');
}
refresh();
</script></body></html>
"""


def safe(s):
    s = re.sub(r"[^A-Za-z0-9._-]+", "-", s).strip("-.")
    return s[:60]


# --- minimal QR encoder (byte mode, EC level L, versions 1-5, mask 0) ---
_QR_SIZES = {1: (19, 7), 2: (34, 10), 3: (55, 15), 4: (80, 20), 5: (108, 26)}  # data, EC codewords


def _gf_mul(x, y):
    z = 0
    for i in range(7, -1, -1):
        z = (z << 1) ^ ((z >> 7) * 0x11D)
        z ^= ((y >> i) & 1) * x
    return z


def _rs_remainder(data, degree):
    div = [0] * (degree - 1) + [1]
    root = 1
    for _ in range(degree):
        for j in range(degree):
            div[j] = _gf_mul(div[j], root)
            if j + 1 < degree:
                div[j] ^= div[j + 1]
        root = _gf_mul(root, 2)
    rem = [0] * degree
    for b in data:
        factor = b ^ rem.pop(0)
        rem.append(0)
        for i, coef in enumerate(div):
            rem[i] ^= _gf_mul(coef, factor)
    return rem


def qr_matrix(text):
    """Return a square list of rows of booleans (True = dark) encoding text."""
    raw = text.encode("utf-8")
    for version, (ndata, nec) in sorted(_QR_SIZES.items()):
        if len(raw) + 2 <= ndata:
            break
    else:
        raise ValueError("text too long for QR code")
    bits = [0, 1, 0, 0] + [(len(raw) >> i) & 1 for i in range(7, -1, -1)]
    for b in raw:
        bits += [(b >> i) & 1 for i in range(7, -1, -1)]
    bits += [0] * min(4, ndata * 8 - len(bits))
    bits += [0] * (-len(bits) % 8)
    data = [int("".join(map(str, bits[i:i + 8])), 2) for i in range(0, len(bits), 8)]
    pad = 0xEC
    while len(data) < ndata:
        data.append(pad)
        pad ^= 0xEC ^ 0x11
    codewords = data + _rs_remainder(data, nec)

    n = version * 4 + 17
    mod = [[False] * n for _ in range(n)]
    func = [[False] * n for _ in range(n)]

    def put(x, y, dark):
        mod[y][x] = bool(dark)
        func[y][x] = True

    for i in range(n):  # timing
        put(6, i, i % 2 == 0)
        put(i, 6, i % 2 == 0)
    for cx, cy in ((3, 3), (n - 4, 3), (3, n - 4)):  # finders + separators
        for dy in range(-4, 5):
            for dx in range(-4, 5):
                x, y = cx + dx, cy + dy
                if 0 <= x < n and 0 <= y < n:
                    put(x, y, max(abs(dx), abs(dy)) not in (2, 4))
    if version >= 2:  # single alignment pattern
        for dy in range(-2, 3):
            for dx in range(-2, 3):
                put(n - 7 + dx, n - 7 + dy, max(abs(dx), abs(dy)) != 1)
    fmt = 0b01 << 3 | 0  # EC level L, mask 0
    rem = fmt
    for _ in range(10):
        rem = (rem << 1) ^ ((rem >> 9) * 0x537)
    fbits = (fmt << 10 | rem) ^ 0x5412
    fb = lambda i: (fbits >> i) & 1
    for i in range(6):
        put(8, i, fb(i))
    put(8, 7, fb(6))
    put(8, 8, fb(7))
    put(7, 8, fb(8))
    for i in range(9, 15):
        put(14 - i, 8, fb(i))
    for i in range(8):
        put(n - 1 - i, 8, fb(i))
    for i in range(8, 15):
        put(8, n - 15 + i, fb(i))
    put(8, n - 8, True)

    i = 0  # zigzag data placement, with mask 0 applied
    right = n - 1
    while right >= 1:
        if right == 6:
            right = 5
        for vert in range(n):
            for j in range(2):
                x = right - j
                y = n - 1 - vert if (right + 1) & 2 == 0 else vert
                if func[y][x]:
                    continue
                bit = i < len(codewords) * 8 and (codewords[i >> 3] >> (7 - (i & 7))) & 1
                i += 1
                mod[y][x] = bool(bit) ^ ((x + y) % 2 == 0)
        right -= 2
    return mod


def qr_svg(text, border=4):
    m = qr_matrix(text)
    size = len(m) + border * 2
    path = "".join(f"M{x + border},{y + border}h1v1h-1z"
                   for y, row in enumerate(m) for x, dark in enumerate(row) if dark)
    return (f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {size} {size}" shape-rendering="crispEdges">'
            f'<rect width="{size}" height="{size}" fill="#fff"/><path d="{path}" fill="#000"/></svg>')


def page_url():
    return f"http://{lan_ip()}:{PORT}/"


def list_photos():
    names = [n for n in os.listdir(PHOTO_DIR) if os.path.splitext(n)[1].lower() in IMAGE_EXT]
    return sorted(names, key=lambda n: os.path.getmtime(os.path.join(PHOTO_DIR, n)), reverse=True)


class Handler(BaseHTTPRequestHandler):
    def _send(self, code, body, ctype="text/plain; charset=utf-8"):
        if isinstance(body, str):
            body = body.encode()
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if self.path in ("/", "/index.html"):
            return self._send(200, PAGE.replace("__URL__", page_url()), "text/html; charset=utf-8")
        if self.path == "/qr.svg":
            return self._send(200, qr_svg(page_url()), "image/svg+xml")
        if self.path == "/list":
            return self._send(200, json.dumps(list_photos()), "application/json")
        if self.path.startswith("/photo/"):
            name = os.path.basename(unquote(self.path[len("/photo/"):]))
            path = os.path.join(PHOTO_DIR, name)
            if name in list_photos():
                ext = os.path.splitext(name)[1].lower().lstrip(".")
                ctype = {"jpg": "image/jpeg", "jpeg": "image/jpeg"}.get(ext, f"image/{ext}")
                with open(path, "rb") as f:
                    return self._send(200, f.read(), ctype)
        self._send(404, "not found")

    def do_POST(self):
        if self.path != "/upload":
            return self._send(404, "not found")
        length = int(self.headers.get("Content-Length", 0))
        if not 0 < length <= MAX_BYTES:
            return self._send(400, "bad size")
        data = self.rfile.read(length)
        orig = unquote(self.headers.get("X-Filename", "photo.jpg"))
        label = safe(unquote(self.headers.get("X-Label", "")))
        ext = os.path.splitext(orig)[1].lower()
        if ext not in IMAGE_EXT:
            ext = ".jpg"
        stamp = datetime.datetime.now().strftime("%Y%m%d-%H%M%S")
        prefix = safe(unquote(self.headers.get("X-Prefix", "")))
        base = "-".join(p for p in (prefix, stamp, label) if p)
        name, n = f"{base}{ext}", 1
        while os.path.exists(os.path.join(PHOTO_DIR, name)):
            n += 1
            name = f"{base}-{n}{ext}"
        with open(os.path.join(PHOTO_DIR, name), "wb") as f:
            f.write(data)
        print(f"saved {name} ({length // 1024} KB)")
        self._send(200, json.dumps({"saved": name}), "application/json")

    def log_message(self, fmt, *args):
        pass


def lan_ip():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect(("10.255.255.255", 1))
        return s.getsockname()[0]
    except OSError:
        return "127.0.0.1"
    finally:
        s.close()


if __name__ == "__main__":
    print(f"Saving photos to {PHOTO_DIR}")
    print(f"Open on your phone:  {page_url()}")
    HTTPServer(("0.0.0.0", PORT), Handler).serve_forever()
