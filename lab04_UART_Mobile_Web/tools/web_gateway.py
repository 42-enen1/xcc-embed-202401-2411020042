#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
1103_UART_Mobile_Web PC gateway: serial -> HTTP, phone web monitor.

Role (per lab sheet): the PC is the serial-to-network gateway. The board has
no Wi-Fi. One persistent serial connection is opened in the reader thread; the
web page only polls the in-memory cache, it never re-opens the device or
re-samples the sensor per request.

Uplink text frames from STM32F407ZET6 (USART1, 115200 8-N-1, CR/LF):
    ENV,YYYY-MM-DD,Weekday,HH:MM:SS,T:tt.d,H:hh.h   valid DHT11 sample
    ERR,RETRY|ERROR,T:tt.d,H:hh.h                    sensor failure, old values kept
    ACK,<cnt>                                        cumulative-count answer per RX byte
    TIME,OK,YYYY-MM-DD HH:MM:SS                      7-byte packet accepted
    TIME,INVALID                                     7-byte packet rejected

Downlink on POST /api/sync: 0xFF boundary probe + 7-byte packet
    [YY,MM,DD,WD,HH,MM,SS]  (YY = year - 2000, WD = 1..7 Monday..Sunday)
The HTTP response is 202 Accepted: the request is only queued/sent. Sync
success is confirmed later by the board's TIME,OK frame, not by the 202.

Usage:
    python web_gateway.py --port COM5
    python web_gateway.py --port COM5 --http-port 8765
    python web_gateway.py --list-ports

Web page: http://<PC-LAN-IP>:8765   (phone joins the same hotspot/Wi-Fi)
"""
import argparse
import threading
import time
import json
import re
import socket
from collections import deque
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

# --------------------------------------------------------------------------- #
# Configuration
# --------------------------------------------------------------------------- #
BAUDRATE = 115200
HTTP_PORT_DEFAULT = 8765
EXPIRE_SECONDS = 7.0          # no valid ENV within 7 s -> mark expired
HISTORY_MAX = 180             # in-memory only, wiped on reboot
RECONNECT_DELAY = 3.0         # seconds between serial reopen attempts

ENV_RE = re.compile(
    r"^ENV,(\d{4})-(\d{2})-(\d{2}),([A-Za-z]+),(\d{2}:\d{2}:\d{2}),"
    r"T:([\d.]+),H:([\d.]+)$")
ERR_RE = re.compile(r"^ERR,([A-Z]+),T:([\d.]+),H:([\d.]+)$")
ACK_RE = re.compile(r"^ACK,(\d+)$")
TIME_RE = re.compile(r"^TIME,(OK|INVALID)(?:,(.*))?$")

# --------------------------------------------------------------------------- #
# Shared state (guarded by STATE_LOCK, re-entrant)
# --------------------------------------------------------------------------- #
STATE_LOCK = threading.RLock()
STATE = {
    "serial_open": False,
    "latest": None,            # dict: date, weekday, time, temp, humi
    "env_ts": None,            # epoch of last valid ENV
    "update_time": None,       # PC receive time string of last valid ENV
    "last_err": None,          # latest ERR code / text
    "last_err_time": None,
    "last_ack": None,
    "last_time": None,         # {result, text, time}
    "seq": 0,                  # valid-sample sequence number
    "history": deque(maxlen=HISTORY_MAX),
}

SERIAL_LOCK = threading.Lock()
SER = None
STOP = threading.Event()


def now_str():
    return datetime.now().strftime("%H:%M:%S")


def lan_ip():
    """Best-effort non-loopback IPv4 address of this PC."""
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.connect(("8.8.8.8", 80))
            return s.getsockname()[0]
    except OSError:
        return "127.0.0.1"


def parse_frame(line):
    """Parse one uplink line and update STATE. Runs in the reader thread."""
    line = line.strip()
    if not line:
        return

    m = ENV_RE.match(line)
    if m:
        date, month, day, weekday, clock, temp, humi = m.groups()
        with STATE_LOCK:
            STATE["latest"] = {
                "date": "%s-%s-%s" % (date, month, day),
                "weekday": weekday,
                "time": clock,
                "temp": float(temp),
                "humi": float(humi),
            }
            STATE["env_ts"] = time.time()
            STATE["update_time"] = now_str()
            STATE["last_err"] = None
            STATE["seq"] += 1
            STATE["history"].append({
                "t": now_str(),
                "temp": float(temp),
                "humi": float(humi),
            })
        return

    m = ERR_RE.match(line)
    if m:
        code, temp, humi = m.groups()
        with STATE_LOCK:
            STATE["last_err"] = code
            STATE["last_err_time"] = now_str()
        return

    m = ACK_RE.match(line)
    if m:
        with STATE_LOCK:
            STATE["last_ack"] = int(m.group(1))
        return

    m = TIME_RE.match(line)
    if m:
        result, text = m.group(1), m.group(2)
        with STATE_LOCK:
            STATE["last_time"] = {"result": result, "text": text or "",
                                  "time": now_str()}
        return


def serial_loop(port):
    """Persistent serial reader: open once, reconnect on failure."""
    global SER
    import serial
    import serial.tools.list_ports

    while not STOP.is_set():
        try:
            with SERIAL_LOCK:
                SER = serial.Serial(port, BAUDRATE, bytesize=8, parity="N",
                                    stopbits=1, timeout=0.2, rtscts=False,
                                    dsrdtr=False)
            with STATE_LOCK:
                STATE["serial_open"] = True
            print("[%s] serial %s opened @ %d" % (now_str(), port, BAUDRATE))

            while not STOP.is_set():
                try:
                    raw = SER.readline()
                except Exception as exc:
                    print("[%s] serial read error: %s" % (now_str(), exc))
                    break
                if not raw:
                    continue
                try:
                    parse_frame(raw.decode("utf-8", errors="ignore"))
                except Exception as exc:
                    print("[%s] frame parse error: %s" % (now_str(), exc))
        except Exception as exc:
            print("[%s] serial %s unavailable: %s" % (now_str(), port, exc))
        finally:
            with SERIAL_LOCK:
                if SER is not None:
                    try:
                        SER.close()
                    except Exception:
                        pass
                SER = None
            with STATE_LOCK:
                STATE["serial_open"] = False
        if not STOP.is_set():
            time.sleep(RECONNECT_DELAY)


def send_sync_packet():
    """Send 0xFF probe + 7-byte local date/time packet. Returns True if written."""
    if SER is None or not SER.is_open:
        return False
    now = datetime.now()
    wd = now.weekday() + 1          # Python Mon=0 -> board 1..7
    packet = bytes([0xFF,
                    now.year - 2000, now.month, now.day, wd,
                    now.hour, now.minute, now.second])
    with SERIAL_LOCK:
        SER.reset_output_buffer()
        SER.write(packet)
    print("[%s] sync packet queued: %s" %
          (now_str(), " ".join("%02X" % b for b in packet)))
    return True


def current_status():
    """offline > expired > error > ok."""
    with STATE_LOCK:
        if not STATE["serial_open"]:
            return "offline"
        if STATE["env_ts"] is None:
            return "expired"
        age = time.time() - STATE["env_ts"]
        if age > EXPIRE_SECONDS:
            return "expired"
        if STATE["last_err"] is not None:
            return "error"
        return "ok"


def snapshot():
    with STATE_LOCK:
        history = list(STATE["history"])
        age_s = (time.time() - STATE["env_ts"]) if STATE["env_ts"] else None
        temps = [h["temp"] for h in history]
        humis = [h["humi"] for h in history]
        return {
            "status": current_status(),
            "serial_open": STATE["serial_open"],
            "latest": STATE["latest"],
            "seq": STATE["seq"],
            "update_time": STATE["update_time"],
            "age_s": round(age_s, 1) if age_s is not None else None,
            "temp_min": min(temps) if temps else None,
            "temp_max": max(temps) if temps else None,
            "humi_min": min(humis) if humis else None,
            "humi_max": max(humis) if humis else None,
            "last_err": STATE["last_err"],
            "last_err_time": STATE["last_err_time"],
            "last_ack": STATE["last_ack"],
            "last_time": STATE["last_time"],
            "history": history,
            "expire_s": EXPIRE_SECONDS,
        }


# --------------------------------------------------------------------------- #
# Web page (dark tech style, matches the lab reference screenshots)
# --------------------------------------------------------------------------- #
INDEX_HTML = """<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<title>ENV Station · 环境监测</title>
<style>
  * { margin:0; padding:0; box-sizing:border-box; }
  body { background:#070b14; color:#e6f0ff; font-family:-apple-system,"Microsoft YaHei",sans-serif;
         min-height:100vh; padding:22px 18px 30px; }
  .wrap { max-width:460px; margin:0 auto; }
  .top { display:flex; justify-content:space-between; align-items:center;
         letter-spacing:3px; font-size:15px; margin-bottom:26px; }
  .top .brand { color:#e6f0ff; }
  .top .brand em { color:#5eead4; font-style:normal; }
  .top .chip { color:#5b6b8c; font-size:12px; letter-spacing:2px; }
  .eyebrow { color:#5eead4; letter-spacing:3px; font-size:12px; margin-bottom:10px; }
  h1 { font-size:30px; font-weight:700; margin-bottom:10px; }
  .desc { color:#8fa3c8; font-size:14px; margin-bottom:20px; }
  .statusline { display:flex; align-items:center; gap:9px; font-size:14px; margin-bottom:22px; }
  .dot { width:9px; height:9px; border-radius:50%; background:#888; }
  .ok { color:#34d399; } .ok .dot { background:#34d399; box-shadow:0 0 10px #34d399; }
  .error { color:#fbbf24; } .error .dot { background:#fbbf24; }
  .expired { color:#f97316; } .expired .dot { background:#f97316; }
  .offline { color:#ef4444; } .offline .dot { background:#ef4444; }
  .block { padding:20px 0; border-top:1px solid #1b2740; }
  .rowlabel { display:flex; justify-content:space-between; font-size:14px; color:#8fa3c8; margin-bottom:8px; }
  .rowlabel .en { letter-spacing:2px; font-size:12px; color:#5b6b8c; }
  .measure { display:flex; align-items:flex-end; justify-content:space-between; gap:12px; }
  .big { font-size:52px; font-weight:700; line-height:1; }
  .big small { font-size:18px; font-weight:400; color:#8fa3c8; margin-left:6px; }
  .temp .big { color:#5eead4; }
  .humi .big { color:#60a5fa; }
  .minmax { color:#5b6b8c; font-size:13px; margin-top:10px; }
  .spark { width:120px; height:48px; }
  .trend-head { display:flex; justify-content:space-between; align-items:center; margin-bottom:10px; }
  .trend-head .t { font-size:16px; }
  .trend-head .n { color:#5b6b8c; font-size:12px; letter-spacing:1px; }
  .legend { display:flex; gap:18px; font-size:12px; color:#8fa3c8; margin-bottom:8px; }
  .legend i { display:inline-block; width:14px; height:2px; vertical-align:middle; margin-right:6px; }
  .legend .lt i { background:#5eead4; } .legend .lh i { background:#60a5fa; }
  canvas.main { width:100%; height:150px; display:block; }
  .axis { display:flex; justify-content:space-between; color:#5b6b8c; font-size:12px; margin-top:4px; }
  .note { text-align:center; color:#5b6b8c; font-size:12px; margin-top:6px; }
  .meta { display:grid; grid-template-columns:1fr 1fr; gap:18px 12px; padding:20px 0; border-top:1px solid #1b2740; }
  .meta .k { color:#8fa3c8; font-size:13px; margin-bottom:6px; }
  .meta .v { font-size:17px; font-weight:600; }
  button { width:100%; padding:15px; border:1px solid #14524a; border-radius:12px;
           background:rgba(94,234,212,.08); color:#5eead4; font-size:16px; font-weight:700;
           cursor:pointer; margin-top:8px; }
  button:active { opacity:.85; }
  .confirm { text-align:center; color:#8fa3c8; font-size:13px; margin-top:14px; min-height:18px; }
  .footer { text-align:center; color:#3f4d6b; letter-spacing:2px; font-size:11px; margin-top:22px; }
</style>
</head>
<body>
<div class="wrap">
  <div class="top">
    <div class="brand">ENV <em>/</em> STATION</div>
    <div class="chip">STM32 · DHT11</div>
  </div>

  <div class="eyebrow">LOCAL ENVIRONMENT TELEMETRY</div>
  <h1>感知此刻的环境</h1>
  <div class="desc">温度与湿度，来自开发板的实时测量。</div>

  <div id="status" class="statusline offline"><span class="dot"></span><span id="statusText">串口断开</span></div>

  <div class="block temp">
    <div class="rowlabel"><span>环境温度</span><span class="en">TEMPERATURE</span></div>
    <div class="measure">
      <div>
        <div class="big"><span id="temp">--</span><small>°C</small></div>
        <div class="minmax" id="tempMM">MIN -- / MAX --</div>
      </div>
      <canvas class="spark" id="sparkT" width="120" height="48"></canvas>
    </div>
  </div>

  <div class="block humi">
    <div class="rowlabel"><span>相对湿度</span><span class="en">HUMIDITY</span></div>
    <div class="measure">
      <div>
        <div class="big"><span id="humi">--</span><small>%RH</small></div>
        <div class="minmax" id="humiMM">MIN -- / MAX --</div>
      </div>
      <canvas class="spark" id="sparkH" width="120" height="48"></canvas>
    </div>
  </div>

  <div class="block">
    <div class="trend-head"><span class="t">环境趋势</span><span class="n">180 SAMPLES</span></div>
    <div class="legend"><span class="lt"><i></i>温度 ℃</span><span class="lh"><i></i>湿度 %RH</span></div>
    <canvas class="main" id="trend" width="432" height="150"></canvas>
    <div class="axis"><span id="t0">--</span><span>各曲线独立量程</span><span id="t1">--</span></div>
  </div>

  <div class="meta">
    <div><div class="k">电脑收到数据的时间</div><div class="v" id="update">--</div></div>
    <div><div class="k">采集序号</div><div class="v" id="seq">--</div></div>
    <div><div class="k">传感器状态</div><div class="v" id="sensor">--</div></div>
    <div><div class="k">数据时效</div><div class="v" id="age">--</div></div>
  </div>

  <button onclick="sync()">使用上位机时间校准开发板</button>
  <div class="confirm" id="confirm">--</div>
  <div class="footer">SERIAL TO WEB · LOCAL NETWORK · 115200 BPS</div>
</div>

<script>
const STATUS_TEXT = {ok:"实时连接 · 每秒刷新", error:"传感器异常 · 保留旧值",
                     expired:"数据过期", offline:"串口断开"};
const SENSOR_TEXT = {ok:"采集正常", error:"异常", expired:"过期", offline:"断开"};

function fmt(v){ return v==null ? "--" : v.toFixed(1); }

function refresh(){
  fetch("/api/data").then(r=>r.json()).then(d=>{
    const st = d.status;
    const box = document.getElementById("status");
    box.className = "statusline " + st;
    document.getElementById("statusText").textContent = STATUS_TEXT[st] || st;

    if(d.latest){
      document.getElementById("temp").textContent = fmt(d.latest.temp);
      document.getElementById("humi").textContent = fmt(d.latest.humi);
    } else {
      document.getElementById("temp").textContent = "--";
      document.getElementById("humi").textContent = "--";
    }
    document.getElementById("tempMM").textContent =
      "MIN " + fmt(d.temp_min) + " / MAX " + fmt(d.temp_max);
    document.getElementById("humiMM").textContent =
      "MIN " + fmt(d.humi_min) + " / MAX " + fmt(d.humi_max);
    document.getElementById("update").textContent = d.update_time || "--";
    document.getElementById("seq").textContent = d.seq || "--";
    document.getElementById("sensor").textContent = SENSOR_TEXT[st] || st;
    document.getElementById("age").textContent =
      d.age_s==null ? "--" : Math.floor(d.age_s) + " 秒前";

    const lt = d.last_time;
    if(lt && lt.result==="OK"){
      document.getElementById("confirm").textContent =
        "开发板已确认校时成功：" + (lt.text || lt.time);
    } else if(lt && lt.result==="INVALID"){
      document.getElementById("confirm").textContent = "校时被开发板拒绝（TIME,INVALID）";
    } else {
      document.getElementById("confirm").textContent = "--";
    }
    drawTrend(d.history || []);
  }).catch(()=>{
    const box = document.getElementById("status");
    box.className = "statusline offline";
    document.getElementById("statusText").textContent = "服务不可用";
    document.getElementById("sensor").textContent = "断开";
  });
}

function path(ctx, hist, key, color, pad){
  if(!hist.length) return;
  const vals = hist.map(h=>h[key]);
  const mn = Math.min(...vals), mx = Math.max(...vals);
  const X = i => hist.length===1 ? ctx.canvas.width/2 : i*(ctx.canvas.width-2*pad)/(hist.length-1)+pad;
  const Y = v => ctx.canvas.height-8-(v-mn)/((mx-mn)||1)*(ctx.canvas.height-16);
  ctx.beginPath();
  hist.forEach((h,i)=>{ i?ctx.lineTo(X(i),Y(h[key])):ctx.moveTo(X(i),Y(h[key])); });
  ctx.strokeStyle = color; ctx.lineWidth = 1.6; ctx.stroke();
}

function drawTrend(hist){
  const c = document.getElementById("trend"), ctx = c.getContext("2d");
  ctx.clearRect(0,0,c.width,c.height);
  path(ctx, hist, "temp", "#5eead4", 10);
  path(ctx, hist, "humi", "#60a5fa", 10);
  document.getElementById("t0").textContent = hist.length ? hist[0].t : "--";
  document.getElementById("t1").textContent = hist.length ? hist[hist.length-1].t : "--";

  const st = document.getElementById("sparkT"), sctx = st.getContext("2d");
  sctx.clearRect(0,0,st.width,st.height); path(sctx, hist, "temp", "#5eead4", 6);
  const sh = document.getElementById("sparkH"), hctx = sh.getContext("2d");
  hctx.clearRect(0,0,sh.width,sh.height); path(hctx, hist, "humi", "#60a5fa", 6);
}

function sync(){
  fetch("/api/sync",{method:"POST"}).then(r=>r.json()).then(d=>{
    if(d.code===202){ document.getElementById("confirm").textContent = d.msg; }
    else { document.getElementById("confirm").textContent = d.msg; }
  }).catch(()=>{ document.getElementById("confirm").textContent = "校时请求失败：服务不可用"; });
}

setInterval(refresh,1000);
refresh();
</script>
</body>
</html>"""


class Handler(BaseHTTPRequestHandler):
    def log_message(self, fmt, *args):
        pass  # keep console clean

    def _send_json(self, obj, code=200):
        body = json.dumps(obj, ensure_ascii=False).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Access-Control-Allow-Origin", "*")
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if self.path in ("/", "/index.html"):
            body = INDEX_HTML.encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        elif self.path == "/api/data":
            self._send_json(snapshot())
        else:
            self._send_json({"code": 404, "msg": "not found"}, 404)

    def do_POST(self):
        if self.path == "/api/sync":
            ok = send_sync_packet()
            if ok:
                # 202 Accepted: queued/sent, NOT a sync success confirmation.
                self._send_json({"code": 202, "msg": "校时指令已排队，等待开发板 TIME 确认"}, 202)
            else:
                self._send_json({"code": 503, "msg": "串口断开，校时未发送"}, 503)
        else:
            self._send_json({"code": 404, "msg": "not found"}, 404)


def list_ports():
    import serial.tools.list_ports
    for p in serial.tools.list_ports.comports():
        print("%-12s %s" % (p.device, p.description))


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", help="serial port, e.g. COM5")
    ap.add_argument("--http-port", type=int, default=HTTP_PORT_DEFAULT)
    ap.add_argument("--list-ports", action="store_true")
    args = ap.parse_args()

    if args.list_ports:
        list_ports()
        return

    if args.port:
        reader = threading.Thread(target=serial_loop, args=(args.port,), daemon=True)
        reader.start()
    else:
        print("[%s] no --port given: HTTP only, serial offline" % now_str())

    server = ThreadingHTTPServer(("0.0.0.0", args.http_port), Handler)
    print("[%s] HTTP gateway on http://0.0.0.0:%d" % (now_str(), args.http_port))
    print("[%s] phone/other device: http://%s:%d" %
          (now_str(), lan_ip(), args.http_port))
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        STOP.set()
        server.shutdown()


if __name__ == "__main__":
    main()
