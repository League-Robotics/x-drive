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
  h1 { font-size: 1.3rem; margin: 0 0 12px; }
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
<h1>X-Drive part photos</h1>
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
            return self._send(200, PAGE, "text/html; charset=utf-8")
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
    print(f"Open on your phone:  http://{lan_ip()}:{PORT}/")
    HTTPServer(("0.0.0.0", PORT), Handler).serve_forever()
