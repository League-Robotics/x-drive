package org.jointheleague.xdrive

/** GET /log: the phone's log as a live page. Polls /heard; turns grouped, newest first. */
object LogPage {
    val HTML = """<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>League XDrive: log</title>
<style>
  body { background:#121212; color:#e0e0e0; font:14px/1.45 ui-monospace, Menlo, Consolas, monospace; margin:0; }
  header { position:sticky; top:0; background:#1e1e1e; padding:10px 14px; display:flex; gap:16px; align-items:center; flex-wrap:wrap; border-bottom:1px solid #333; }
  h1 { font-size:18px; margin:0; color:#f2a900; font-family:system-ui, sans-serif; }
  #state { color:#9e9e9e; }
  main { padding:8px 14px 40px; }
  .turn { border-left:3px solid #f2a900; margin:10px 0; padding:4px 0 4px 10px; background:#181818; }
  .turn h2 { font-size:12px; color:#f2a900; margin:0 0 4px; font-weight:normal; }
  .loose { margin:2px 0; }
  .ev { white-space:pre-wrap; }
  .k { display:inline-block; width:7ch; }
  .src { color:#f48fb1; }
  .detail { color:#8a8a8a; white-space:pre-wrap; margin:0 0 2px 8ch; font-size:12px; }
  .t { color:#666; }
  .heard .x, .decide .x, .think .x { font-weight:bold; }
  label { color:#bdbdbd; font-family:system-ui, sans-serif; }
</style></head><body>
<header><h1>League XDrive · log</h1>
<label><input type="checkbox" id="detail" checked> detail</label>
<label><input type="checkbox" id="debug"> mic debug</label>
<span id="state">connecting…</span></header>
<main id="log"></main>
<script>
const COLORS = {heard:'#90caf9', parse:'#b0bec5', decide:'#ffd54f', answer:'#b0bec5', action:'#ce93d8', result:'#a5d6a7',
  said:'#80cbc4', button:'#fff', issue:'#ef9a9a', cleared:'#a5d6a7', link:'#ffcc80', mode:'#fff', think:'#f48fb1',
  tool:'#ce93d8', plan:'#ffd54f', error:'#ef5350', mic:'#757575', handoff:'#f48fb1', agent:'#f48fb1', shown:'#fff', played:'#80cbc4'};
let events = [], last = 0;
const ${'$'} = id => document.getElementById(id);
const esc = s => String(s).replace(/[&<>]/g, c => ({'&':'&amp;','<':'&lt;','>':'&gt;'}[c]));
const hms = t => new Date(t * 1000).toTimeString().slice(0, 8);
function line(e, loose) {
  const c = COLORS[e.kind] || '#e0e0e0';
  const src = (e.source !== 'phone' && e.source !== 'mic') ? '<span class="src">[' + esc(e.source) + ']</span> ' : '';
  let h = '<div class="ev ' + esc(e.kind) + '" style="color:' + c + '">' + (loose ? '<span class="t">' + hms(e.t) + '</span> ' : '') +
          '<span class="k">' + esc(e.kind) + '</span><span class="x">' + src + esc(e.text) + '</span></div>';
  if (${'$'}('detail').checked && e.detail) h += '<div class="detail">' + esc(e.detail) + '</div>';
  return h;
}
function render() {
  const dbg = ${'$'}('debug').checked;
  const groups = new Map();
  for (const e of events) {
    if (e.debug && !dbg) continue;
    const k = e.turn > 0 ? 't' + e.turn : 'e' + e.id;
    if (!groups.has(k)) groups.set(k, []);
    groups.get(k).push(e);
  }
  const gs = [...groups.values()].sort((a, b) => b[b.length - 1].id - a[a.length - 1].id).slice(0, 300);
  ${'$'}('log').innerHTML = gs.map(g => g[0].turn > 0
      ? '<div class="turn"><h2>turn ' + g[0].turn + ' · ' + hms(g[0].t) + '</h2>' + g.map(e => line(e, false)).join('') + '</div>'
      : '<div class="loose">' + line(g[0], true) + '</div>').join('');
}
async function poll() {
  try {
    const r = await fetch('/heard?debug=1&since=' + last);
    const j = await r.json();
    if (j.events.length) {
      events = events.concat(j.events).slice(-2000);
      last = events[events.length - 1].id;
      render();
    }
    ${'$'}('state').textContent = 'live · ' + events.length + ' lines';
  } catch (e) { ${'$'}('state').textContent = 'phone not answering'; }
  setTimeout(poll, 1000);
}
${'$'}('detail').onchange = render; ${'$'}('debug').onchange = render;
poll();
</script></body></html>"""
}
