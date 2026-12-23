"""Thrust-hold digital twin + live web dashboard (expo demo).

    python tools/start_broker.py                 (terminal 1, if not running)
    python tools/twin_dashboard.py               (terminal 2)  ->  open http://localhost:8080

The story: the twin learns what a HEALTHY propeller does at a gentle throttle (about 10 %): the thrust it
makes and the thrust it makes per rpm^2. It then HOLDS that thrust. With a healthy prop the throttle stays
flat. With a damaged prop (bird strike, chip) the same thrust needs more effort, so the twin raises the
throttle by itself, sees thrust-per-rpm^2 (prop health theta) drop, and flags WARNING / ANOMALY.
Hard limits: throttle never above --u-max (default 20 %); stops on lost telemetry, low battery, over-speed.

On the bench the twin reads thrust from the load cell (in flight the same job would use motor current).
Talks to the rig with the same MQTT topics as the MATLAB app: telemetry in; twin (heartbeat) and cmd out.
"""
import argparse, csv, json, os, queue, threading, time
from collections import deque
from datetime import datetime
from http.server import ThreadingHTTPServer, BaseHTTPRequestHandler

import paho.mqtt.client as mqtt

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
ap = argparse.ArgumentParser()
ap.add_argument("--asset", default="A2217-01")
ap.add_argument("--host", default="localhost")
ap.add_argument("--port", type=int, default=1883)
ap.add_argument("--web", type=int, default=8080)
ap.add_argument("--u-base", type=float, default=0.10, help="gentle throttle used to learn 'healthy'")
ap.add_argument("--u-max", type=float, default=0.20, help="hard throttle ceiling for the demo")
ap.add_argument("--learn-s", type=float, default=12.0, help="seconds averaged to learn healthy (after settling)")
ap.add_argument("--vb-min", type=float, default=10.5)
ap.add_argument("--rpm-max", type=float, default=6000)
ap.add_argument("--healthy-file", default=None, help="memory of the healthy prop+motor (default data/healthy_prop.json)")
a = ap.parse_args()
BASE = f"uavtwin/{a.asset}"
A0, A1 = 1.5, 5.0     # assessment window after spin-up (s): load cell trusted here, before the mount creeps

# ------------------------------------------------------------------ state
lock = threading.Lock()
S = dict(mode="IDLE", armed_req=False, u=0.0, status="IDLE", msg="Ready. Zero the load cell, then Learn healthy.",
         T_target=None, k_h=None, u_h=None, rpm_h=None, vib_h=None, theta=None, effort=None,
         T_f=None, rpm_f=None, link_hz=0.0, last_tel=0.0, latched=False, learn_t0=None, learn_buf=[], integ=0.0,
         spin_t0=None, buf=[], k_run=None, T_hat=None,
         vb_h=None, motor=None, motor_vib=None, motor_status=None, motor_msg="")
HEALTHY_FILE = a.healthy_file or os.path.join(ROOT, "data", "healthy_prop.json")   # the twin's memory of the healthy prop
if os.path.exists(HEALTHY_FILE):
    _h = json.load(open(HEALTHY_FILE))
    S.update(T_target=_h["T_target"], rpm_h=_h["rpm_h"], k_h=_h["k_h"], u_h=_h["u_h"], vib_h=_h.get("vib_h"), vb_h=_h.get("vb_h"))
tel = {}                       # latest telemetry
hist = deque(maxlen=20 * 120)  # 2 min of 20 Hz points for late joiners
events = deque(maxlen=200)
subscribers = []               # SSE queues
tel_times = deque(maxlen=60)
log_f = log_w = None


EV_ID = [0]


def event(text, level="info"):
    EV_ID[0] += 1
    e = {"id": EV_ID[0], "t": datetime.now().strftime("%H:%M:%S"), "text": text, "level": level}
    events.append(e)
    print(f"[{e['t']}] {text}", flush=True)
    return e


def open_log():
    global log_f, log_w
    os.makedirs(os.path.join(ROOT, "data", "rig_runs"), exist_ok=True)
    p = os.path.join(ROOT, "data", "rig_runs", datetime.now().strftime("%Y%m%d_%H%M%S") + "_thrusthold.csv")
    log_f = open(p, "w", newline="")
    log_w = csv.writer(log_f)
    log_w.writerow(["wall_s", "mode", "u_cmd", "rpm", "T_g", "T_f", "T_hat", "T_target", "theta", "effort", "status", "vb", "vib", "u_applied"])
    event(f"logging to {os.path.relpath(p, ROOT)}")


# ------------------------------------------------------------------ MQTT
cli = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id="twin-dashboard")


def on_connect(c, u, f, rc, p=None):
    c.subscribe([(f"{BASE}/telemetry", 0), (f"{BASE}/status", 1)])
    event("connected to MQTT broker")


def on_message(c, u, m):
    if m.topic.endswith("/status"):
        event(f"rig status: {m.payload.decode(errors='replace')}")
        return
    try:
        d = json.loads(m.payload)
    except ValueError:
        return
    now = time.time()
    with lock:
        tel.update(d)
        S["last_tel"] = now
        tel_times.append(now)
        if len(tel_times) > 5:
            S["link_hz"] = (len(tel_times) - 1) / max(1e-3, tel_times[-1] - tel_times[0])


cli.on_connect, cli.on_message = on_connect, on_message
cli.connect(a.host, a.port, keepalive=10)
cli.loop_start()


def send_cmd(**kw):
    cli.publish(f"{BASE}/cmd", json.dumps(kw), qos=1)


# ------------------------------------------------------------------ twin loop (20 Hz)
def ema(old, new, alpha):
    return new if old is None else old + alpha * (new - old)


def stop(reason, level="info"):
    S.update(mode="IDLE", armed_req=False, u=0.0, integ=0.0)
    send_cmd(throttle=0.0, arm=False)
    event(reason, level)


def twin_loop():
    last_hb = 0.0
    while True:
        time.sleep(0.05)
        now = time.time()
        with lock:
            d = dict(tel)
            mode = S["mode"]
            fresh = now - S["last_tel"] < 1.0
            rpm = d.get("rpm") or 0.0
            T = d.get("T_g")
            vb = d.get("vb")
            # filtered signals
            if T is not None:
                S["T_f"] = ema(S["T_f"], float(T), 0.12)
            S["rpm_f"] = ema(S["rpm_f"], float(rpm), 0.2)
            # safety
            if mode != "IDLE":
                if not fresh:
                    stop("STOP: telemetry lost > 1 s", "crit")
                elif vb is not None and 1.0 < vb < a.vb_min:
                    stop(f"STOP: battery {vb:.2f} V below {a.vb_min} V", "crit")
                elif rpm > a.rpm_max:
                    stop(f"STOP: speed {rpm:.0f} rpm above {a.rpm_max:.0f}", "crit")
                mode = S["mode"]
            # --- assess the propeller in a short window right after spin-up (before the printed mount creeps):
            #     k = thrust / (rpm/1000)^2 from the load cell, then the twin PREDICTS thrust from rpm with that k.
            if mode in ("LEARN", "HOLD"):
                if S["spin_t0"] is None and rpm > 500:
                    S["spin_t0"] = now
                el = (now - S["spin_t0"]) if S["spin_t0"] else 0.0
                if S["spin_t0"] and A0 <= el <= A1 and T is not None and rpm > 500 and S["k_run"] is None:
                    S["buf"].append((float(T), float(rpm), d.get("vib") or 0.0, float(vb or 0.0)))
                if S["k_run"] is None:
                    S["u"] = a.u_base
                    left = max(0.0, A1 - el) if S["spin_t0"] else A1
                    S["msg"] = (f"Learning the healthy propeller… {left:.0f} s" if mode == "LEARN"
                                else f"Twin checking this propeller at {100 * a.u_base:.0f} %… {left:.0f} s")
                    if S["spin_t0"] and el > A1 and len(S["buf"]) > 15:
                        b = S["buf"]
                        Tm = sum(x[0] for x in b) / len(b); Rm = sum(x[1] for x in b) / len(b)
                        k = Tm / (Rm / 1000.0) ** 2
                        expected = (S["k_h"] or 0) * (Rm / 1000.0) ** 2
                        if Rm > 1000 and (Tm < 5.0 or (expected > 0 and Tm < 0.2 * expected)):
                            # spinning normally but (almost) no thrust on the load cell: a prop cannot do that -> sensor fault
                            stop(f"LOAD CELL FAULT: {Tm:.0f} g at {Rm:.0f} rpm (expected ~{expected:.0f} g). "
                                 f"Motor stopped. Check the load cell wires (E+ E- A- A+).", "crit")
                            S.update(status="SENSOR FAULT", latched=False,
                                     msg="Load cell reads no thrust while the prop spins normally. Not a prop fault: check the load cell wiring.")
                            motor_check(b)
                            continue
                        if mode == "LEARN":
                            S.update(T_target=Tm, rpm_h=Rm, k_h=k, u_h=a.u_base, vib_h=sum(x[2] for x in b) / len(b),
                                     vb_h=(sum(x[3] for x in b) / len(b)) or None,
                                     k_run=k, theta=1.0, integ=0.0, mode="HOLD", latched=False)
                            event(f"healthy learned: {Tm:.0f} g at {Rm:.0f} rpm, throttle {100 * a.u_base:.0f} %  -> holding this thrust", "good")
                            json.dump({k2: S[k2] for k2 in ("T_target", "rpm_h", "k_h", "u_h", "vib_h", "vb_h")} | {"learned": datetime.now().isoformat()},
                                      open(HEALTHY_FILE, "w"), indent=1)
                        else:
                            S.update(k_run=k, theta=k / S["k_h"], integ=0.0)
                            event(f"prop check: {Tm:.0f} g at {Rm:.0f} rpm -> thrust per rpm² is {100 * k / S['k_h']:.0f} % of healthy",
                                  "good" if abs(k / S["k_h"] - 1) <= 0.08 else "warn")
                        motor_check(b)
                else:
                    # twin thrust estimate from the speed sensor and the assessed propeller
                    S["T_hat"] = S["k_run"] * ((S["rpm_f"] or 0.0) / 1000.0) ** 2
                    e = (S["T_target"] - S["T_hat"]) / max(1.0, S["T_target"])
                    if abs(e) < 0.015:
                        e = 0.0                                        # small deadband: healthy stays flat
                    S["integ"] = min(max(S["integ"] + 0.08 * e * 0.05, -0.02), a.u_max - a.u_base)
                    S["u"] = min(max(a.u_base + S["integ"] + 0.02 * e, 0.06), a.u_max)
                    S["effort"] = S["u"] / S["u_h"]
            mode = S["mode"]
            # status
            th, ef = S["theta"], S["effort"]
            if mode == "HOLD" and th is not None:
                dth = abs(th - 1.0)                       # any change from the healthy prop counts, up or down
                if S["latched"] or dth > 0.15 or (ef or 1) > 1.35 or S["u"] >= a.u_max - 1e-4:
                    if not S["latched"]:
                        event(f"ANOMALY: prop behaves {100 * (th - 1):+.0f} % vs healthy; twin throttle {100 * S['u']:.1f} % "
                              f"(healthy {100 * S['u_h']:.0f} %) to hold thrust", "crit")
                    S["latched"], st = True, "ANOMALY"
                    if th < 1:
                        S["msg"] = (f"Propeller damaged: {100 * (1 - th):.0f} % less thrust per turn. Same thrust needs "
                                    f"{100 * ((ef or 1) - 1):.0f} % more effort. Land and replace the prop.")
                    else:
                        S["msg"] = (f"Not the healthy propeller: it pushes {100 * (th - 1):.0f} % harder per turn and loads the motor "
                                    f"differently. Unknown prop: inspect before flight.")
                elif dth > 0.08 or (ef or 1) > 1.15:
                    st = "WARNING"
                    S["msg"] = (f"Prop health dropping ({th:.2f}). Twin adding throttle to hold thrust." if th < 1 else
                                f"Propeller differs from the healthy one ({th:.2f}). Watch it.")
                else:
                    st = "HEALTHY"
                    S["msg"] = "Healthy propeller. Thrust held at the same, steady throttle. Fit to fly."
                if st != S["status"] and st == "WARNING":
                    event(f"WARNING: prop health {th:.2f}, throttle {100 * S['u']:.1f} %", "warn")
                if S["motor_status"] == "ANOMALY" and st != "ANOMALY":
                    st, S["latched"] = "ANOMALY", True
                    S["msg"] = f"Motor fault: {S['motor_msg']}. The propeller is fine. Do not fly."
                elif S["motor_status"] == "WARNING" and st == "HEALTHY":
                    st, S["msg"] = "WARNING", f"Propeller healthy, but check the motor: {S['motor_msg']}."
                S["status"] = st
            elif mode == "LEARN":
                S["status"] = "LEARNING"
            elif mode == "IDLE" and S["status"] != "SENSOR FAULT":
                S["status"] = "IDLE" if not S["latched"] else "ANOMALY"
            u = S["u"] if S["mode"] != "IDLE" else 0.0
            status = S["status"]
            point = dict(t=round(now, 2), u=round(100 * u, 2), rpm=rpm, T=T, T_f=S["T_f"], T_hat=S["T_hat"], T_target=S["T_target"],
                         theta=S["theta"], effort=S["effort"], status=status, vb=vb, vib=d.get("vib"),
                         u_app=d.get("u"), armed=d.get("armed"), mode=S["mode"])
            hist.append(point)
            if log_w and S["mode"] != "IDLE":
                log_w.writerow([f"{now:.2f}", S["mode"], f"{u:.4f}", rpm, T, S["T_f"], S["T_hat"], S["T_target"], S["theta"],
                                S["effort"], status, vb, d.get("vib"), d.get("u")])
        # heartbeat 5 Hz + command
        if now - last_hb >= 0.2:
            last_hb = now
            cli.publish(f"{BASE}/twin", json.dumps({"status": status if status in ("HEALTHY", "WARNING", "ANOMALY") else "HEALTHY",
                                                    "u_limit": a.u_max, "theta": S["theta"] or 1.0}), qos=0)
            if S["mode"] != "IDLE":
                send_cmd(throttle=round(u, 4))
        msg = json.dumps({"type": "state", "point": point, "S": public_state()})
        for q in list(subscribers):
            try:
                q.put_nowait(msg)
            except queue.Full:
                pass


def motor_check(b):
    """Motor verdict from the same 5 s check at fixed throttle: speed per volt vs the healthy motor, plus vibration.
    Extra vibration is blamed on the motor only when the propeller itself looks healthy."""
    Rm = sum(x[1] for x in b) / len(b); Vm = sum(x[3] for x in b) / len(b); vibm = sum(x[2] for x in b) / len(b)
    if not (S.get("vb_h") and Vm > 1.0 and S["rpm_h"]):
        S.update(motor=None, motor_status=None, motor_msg="motor check needs battery voltage"); return
    m = (Rm / Vm) / (S["rpm_h"] / S["vb_h"])
    vi = vibm / S["vib_h"] if S.get("vib_h") else None
    prop_ok = S["theta"] is not None and abs(S["theta"] - 1.0) <= 0.08
    if abs(m - 1) > 0.08:
        ms, why = "ANOMALY", f"speed per volt {100 * m:.0f} % of healthy (bearing friction / winding?)"
    elif abs(m - 1) > 0.05 or (vi is not None and vi > 2.0 and prop_ok):
        ms, why = "WARNING", (f"speed per volt {100 * m:.0f} %" if abs(m - 1) > 0.05 else f"vibration {vi:.1f}x healthy with a healthy prop")
    else:
        ms, why = "HEALTHY", f"speed per volt {100 * m:.0f} % of healthy" + (f", vibration {vi:.1f}x" if vi is not None else "")
        if vi is not None and vi > 2.0 and not prop_ok:
            why += " (from the propeller)"
    S.update(motor=m, motor_vib=vi, motor_status=ms, motor_msg=why)
    event(f"motor check: {why} -> MOTOR {ms}", "good" if ms == "HEALTHY" else ("warn" if ms == "WARNING" else "crit"))


def public_state():
    keys = ("mode", "status", "msg", "T_target", "T_hat", "k_run", "motor", "motor_vib", "motor_status", "motor_msg", "k_h", "u_h", "rpm_h", "vib_h", "theta", "effort", "link_hz", "latched")
    out = {k: S[k] for k in keys}
    out.update(u_base=a.u_base, u_max=a.u_max, tel=dict(rho=tel.get("rho"), vb=tel.get("vb"), vib=tel.get("vib"),
               twin=tel.get("twin"), u_limit=tel.get("u_limit"), armed=tel.get("armed"), temp_c=tel.get("temp_c")))
    return out


# ------------------------------------------------------------------ actions
def action(name):
    with lock:
        if name == "stop":
            stop("STOP pressed: motor off", "warn")
        elif name == "tare":
            if S["mode"] != "IDLE":
                return "stop the motor first"
            send_cmd(tare=True)
            event("load cell zeroed (motor stopped)")
        elif name == "learn":
            if S["mode"] != "IDLE":
                return "already running"
            if time.time() - S["last_tel"] > 1.0:
                return "no telemetry from the rig"
            if log_w is None:
                open_log()
            S.update(mode="LEARN", learn_t0=time.time(), spin_t0=None, buf=[], k_run=None, T_hat=None, theta=None, effort=None,
                     motor=1.0, motor_vib=1.0, motor_status="HEALTHY", motor_msg="learning the healthy motor",
                     latched=False, u=a.u_base, integ=0.0, status="LEARNING")
            send_cmd(throttle=0.0, arm=True)
            event(f"learning healthy at {100 * a.u_base:.0f} % throttle (settle 6 s, then {a.learn_s:.0f} s)")
        elif name == "hold":
            if S["T_target"] is None:
                return "learn healthy first"
            if S["mode"] != "IDLE":
                return "already running"
            if log_w is None:
                open_log()
            S.update(mode="HOLD", u=a.u_base, integ=0.0, latched=False, theta=None, effort=None, status="CHECKING",
                     spin_t0=None, buf=[], k_run=None, T_hat=None, motor=None, motor_vib=None, motor_status=None, motor_msg="")
            send_cmd(throttle=0.0, arm=True)
            event(f"new run: twin checks the propeller at {100 * a.u_base:.0f} %, then holds the healthy thrust {S['T_target']:.0f} g (max {100 * a.u_max:.0f} %)")
        elif name == "reset":
            S["latched"] = False
            event("alarm reset")
        else:
            return "unknown action"
    return "ok"


# ------------------------------------------------------------------ web
PAGE = os.path.join(HERE, "dashboard", "index.html")


class H(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def do_GET(self):
        if self.path in ("/", "/index.html"):
            body = open(PAGE, "rb").read()
            self.send_response(200); self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(body))); self.end_headers(); self.wfile.write(body)
        elif self.path.startswith("/static/"):
            name = os.path.basename(self.path[len("/static/"):])                 # no sub-paths
            fp = os.path.join(HERE, "dashboard", name)
            if not os.path.isfile(fp):
                self.send_error(404); return
            body = open(fp, "rb").read()
            ctype = {".webp": "image/webp", ".png": "image/png", ".jpg": "image/jpeg", ".svg": "image/svg+xml"}.get(
                os.path.splitext(name)[1].lower(), "application/octet-stream")
            self.send_response(200); self.send_header("Content-Type", ctype)
            self.send_header("Cache-Control", "max-age=3600")
            self.send_header("Content-Length", str(len(body))); self.end_headers(); self.wfile.write(body)
        elif self.path == "/events":
            q = queue.Queue(maxsize=50)
            subscribers.append(q)
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream"); self.send_header("Cache-Control", "no-cache")
            self.end_headers()
            try:
                with lock:
                    init = json.dumps({"type": "init", "hist": list(hist)[-1200:], "events": list(events)})
                self.wfile.write(f"data: {init}\n\n".encode()); self.wfile.flush()
                last_id = EV_ID[0]
                while True:
                    msg = q.get(timeout=5)
                    self.wfile.write(f"data: {msg}\n\n".encode())
                    new = [e for e in list(events) if e["id"] > last_id]
                    if new:
                        last_id = new[-1]["id"]
                        self.wfile.write(f"data: {json.dumps({'type': 'events', 'events': new})}\n\n".encode())
                    self.wfile.flush()
            except Exception:
                pass
            finally:
                subscribers.remove(q)
        else:
            self.send_error(404)

    def do_POST(self):
        if self.path.startswith("/api/"):
            r = action(self.path[5:])
            body = json.dumps({"result": r}).encode()
            self.send_response(200); self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body))); self.end_headers(); self.wfile.write(body)
        else:
            self.send_error(404)


threading.Thread(target=twin_loop, daemon=True).start()
if S["k_h"]:
    event(f"healthy prop remembered: {S['T_target']:.0f} g at {S['rpm_h']:.0f} rpm (data/healthy_prop.json)", "good")
event(f"twin dashboard on http://localhost:{a.web}  (healthy throttle {100 * a.u_base:.0f} %, hard max {100 * a.u_max:.0f} %)")
try:
    ThreadingHTTPServer(("127.0.0.1", a.web), H).serve_forever()
except KeyboardInterrupt:
    pass
finally:
    send_cmd(throttle=0.0, arm=False)
    time.sleep(0.3)
    if log_f:
        log_f.close()
