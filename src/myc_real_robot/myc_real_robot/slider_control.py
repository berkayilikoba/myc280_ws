cat > /tmp/kol_slider.py << 'EOF'
#!/usr/bin/env python3
import json
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pymycobot import MyCobot280 as MC

port = 8080
speed = 15
offsets = [-167.25, 109.51, 151.61, -0.52, 0.61, 1.93]
physLimits = [
    (-150.0, 150.0),
    (-150.0, 150.0),
    (-150.0, 150.0),
    (-150.0, 150.0),
    (-150.0, 150.0),
    (-150.0, 150.0),
]
sliderLimits = [
    (round(physLimits[i][0] - offsets[i], 2), round(physLimits[i][1] - offsets[i], 2))
    for i in range(6)
]

mc = MC("/dev/ttyACM0", 115200)
time.sleep(1)

ioLock = threading.Lock()
stateLock = threading.Lock()
cancelEvent = threading.Event()
latestTarget = None
workerThread = None
lastError = ""

pageHtml = """<!doctype html>
<html lang="tr"><head><meta charset="utf-8">
<title>myCobot 280 - kaydirici</title>
<style>
body{font-family:system-ui,sans-serif;background:#111;color:#eee;margin:0;padding:24px}
h1{font-size:18px;font-weight:600;margin:0 0 18px}
.s{margin:12px 0}
label{display:inline-block;width:44px;color:#9ab}
input[type=range]{width:58%;vertical-align:middle}
b{display:inline-block;width:70px;text-align:right;color:#7fd;font-variant-numeric:tabular-nums}
#d{font:12px ui-monospace,monospace;color:#9ab;white-space:pre;margin-top:18px;line-height:1.6}
button{background:#2a6;color:#fff;border:0;padding:9px 16px;border-radius:6px;font-size:14px;cursor:pointer;margin-right:8px}
button.k{background:#a33}
</style></head><body>
<h1>myCobot 280 M5 &mdash; eklem kaydiricilari (J1 kilitli)</h1>
<div id="s"></div>
<button onclick="dondur()">DONDUR</button>
<button class="k" onclick="durdur()">ACIL DURDUR</button>
<div id="d">yukleniyor...</div>
<script>
const LIM = %LIM%;
const sliders = [];
const box = document.getElementById('s');
LIM.forEach((r, i) => {
  const d = document.createElement('div');
  d.className = 's';
  const dis = (i === 0) ? ' disabled' : '';
  d.innerHTML = '<label>J' + (i+1) + '</label>' +
    '<input type="range" min="' + r[0] + '" max="' + r[1] + '" step="0.5" value="0" id="j' + i + '"' + dis + '>' +
    '<b id="v' + i + '">0.0</b>';
  box.appendChild(d);
  const el = d.querySelector('input');
  el.addEventListener('input', () => { document.getElementById('v' + i).textContent = parseFloat(el.value).toFixed(1); });
  el.addEventListener('change', gonder);
  sliders.push(el);
});

async function durum() {
  try {
    const r = await fetch('/durum');
    const j = await r.json();
    if (!j.ok) { document.getElementById('d').textContent = 'okuma hatasi: ' + (j.msg || ''); return; }
    j.angles.forEach((a, i) => {
      if (document.activeElement !== sliders[i]) {
        sliders[i].value = a;
        document.getElementById('v' + i).textContent = a.toFixed(1);
      }
    });
    document.getElementById('d').textContent =
      'acilar   : ' + j.angles.map(x => x.toFixed(1)).join(', ') + '\\n' +
      'ham      : ' + j.raw.map(x => x.toFixed(1)).join(', ') + '\\n' +
      'sicaklik : ' + j.temps.join(', ') + '\\n' +
      'hata     : ' + j.error + '   hareket: ' + j.moving +
      (j.msg ? '\\nuyari    : ' + j.msg : '');
  } catch (e) {
    document.getElementById('d').textContent = 'baglanti yok';
  }
}

async function gonder() {
  const a = sliders.map(s => parseFloat(s.value));
  const r = await fetch('/git', {method:'POST', headers:{'Content-Type':'application/json'}, body: JSON.stringify({angles: a})});
  const j = await r.json();
  if (!j.ok) { document.getElementById('d').textContent = 'komut hatasi: ' + (j.msg || ''); }
}

async function dondur() {
  const r = await fetch('/durum');
  const j = await r.json();
  if (j.ok) await fetch('/git', {method:'POST', headers:{'Content-Type':'application/json'}, body: JSON.stringify({angles: j.angles})});
}

async function durdur() {
  await fetch('/durdur', {method:'POST'});
}

setInterval(durum, 1000);
durum();
</script></body></html>"""


def clampVal(val, lo, hi):
    return max(float(lo), min(float(hi), float(val)))


def readCurPhys():
    with ioLock:
        a = mc.get_angles()
    if isinstance(a, list) and len(a) == 6:
        return [clampVal(float(a[i]), physLimits[i][0], physLimits[i][1]) for i in range(6)]
    return None


def sliderToPhys(angles, curPhys):
    out = []
    for i in range(6):
        if i == 0 and curPhys is not None:
            out.append(round(curPhys[0], 2))
        else:
            out.append(round(clampVal(float(angles[i]) + offsets[i], physLimits[i][0], physLimits[i][1]), 2))
    return out


def physToSlider(angles):
    return [
        round(clampVal(float(angles[i]) - offsets[i], sliderLimits[i][0], sliderLimits[i][1]), 2)
        for i in range(6)
    ]


def setErrorMsg(msg):
    global lastError
    with stateLock:
        lastError = msg


def getErrorMsg():
    with stateLock:
        return lastError


def sendDirectPhys(targetPhys):
    with ioLock:
        mc.clear_error_information()
        time.sleep(0.05)
        mc.send_angles(targetPhys, speed)


def workerLoop():
    global latestTarget
    while not cancelEvent.is_set():
        with stateLock:
            targetSlider = latestTarget
            latestTarget = None
        if targetSlider is None:
            time.sleep(0.05)
            continue
        try:
            curPhys = readCurPhys()
            targetPhys = sliderToPhys(targetSlider, curPhys)
            if cancelEvent.is_set():
                return
            sendDirectPhys(targetPhys)
            setErrorMsg("")
        except Exception as exc:
            setErrorMsg(str(exc))


def scheduleTarget(targetSlider):
    global latestTarget, workerThread
    cancelEvent.clear()
    with stateLock:
        latestTarget = list(targetSlider)
        if workerThread is None or not workerThread.is_alive():
            workerThread = threading.Thread(target=workerLoop, daemon=True)
            workerThread.start()


def stopArm():
    global latestTarget
    cancelEvent.set()
    with stateLock:
        latestTarget = None
    with ioLock:
        if hasattr(mc, "stop"):
            mc.stop()


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def writeResp(self, code, body, ctype="application/json; charset=utf-8"):
        raw = body.encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(raw)))
        self.end_headers()
        self.wfile.write(raw)

    def do_GET(self):
        if self.path in ("/", "/index.html"):
            self.writeResp(200, pageHtml.replace("%LIM%", json.dumps(sliderLimits)), "text/html; charset=utf-8")
        elif self.path == "/durum":
            with ioLock:
                try:
                    a = mc.get_angles()
                    t = mc.get_servo_temps()
                    e = mc.get_error_information()
                    m = mc.is_moving()
                    ok = isinstance(a, list) and len(a) == 6
                except Exception as exc:
                    ok, a, t, e, m = False, [], [], -1, -1
                    setErrorMsg(str(exc))
            shown = physToSlider(a) if ok else []
            self.writeResp(
                200,
                json.dumps({
                    "ok": ok,
                    "angles": shown,
                    "raw": a if ok else [],
                    "temps": t,
                    "error": e,
                    "moving": m,
                    "msg": getErrorMsg(),
                }),
            )
        else:
            self.writeResp(404, json.dumps({"ok": False, "msg": "not found"}))

    def do_POST(self):
        n = int(self.headers.get("Content-Length") or 0)
        try:
            data = json.loads(self.rfile.read(n).decode("utf-8")) if n else {}
        except Exception as exc:
            self.writeResp(400, json.dumps({"ok": False, "msg": str(exc)}))
            return

        if self.path == "/git":
            target = data.get("angles") or []
            if len(target) != 6:
                self.writeResp(400, json.dumps({"ok": False, "msg": "invalid angles length"}))
                return
            try:
                clamped = [clampVal(target[i], sliderLimits[i][0], sliderLimits[i][1]) for i in range(6)]
                scheduleTarget(clamped)
                self.writeResp(200, json.dumps({"ok": True, "angles": clamped, "msg": ""}))
            except Exception as exc:
                setErrorMsg(str(exc))
                self.writeResp(500, json.dumps({"ok": False, "msg": str(exc)}))
        elif self.path == "/durdur":
            try:
                stopArm()
                self.writeResp(200, json.dumps({"ok": True, "msg": ""}))
            except Exception as exc:
                setErrorMsg(str(exc))
                self.writeResp(500, json.dumps({"ok": False, "msg": str(exc)}))
        else:
            self.writeResp(404, json.dumps({"ok": False, "msg": "not found"}))


if __name__ == "__main__":
    server = ThreadingHTTPServer(("0.0.0.0", port), Handler)
    print("server ready on http://192.168.0.200:%d" % port)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\nstopping server")
    finally:
        stopArm()
        server.server_close()
        try:
            mc.close()
        except Exception:
            pass
EOF
chmod +x /tmp/kol_slider.py
python3 /tmp/kol_slider.py