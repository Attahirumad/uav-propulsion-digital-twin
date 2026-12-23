"""Automated calibration sweep on the rig (ESP32 or emulator), logged to CSV.

    python tools/rig_sweep.py --max 0.6               # with the twin app running (Live mode)
    python tools/rig_sweep.py --max 0.3 --standalone  # without the app: this script is the supervisor
    python tools/rig_sweep.py --log-only 120          # just record 120 s of telemetry (e.g. fault demo)

Profile: for each repeat, throttle steps up through --levels, holding each for --hold
seconds, then cuts to 0 and records the coast-down (gives rotor inertia J).
Output: data/rig_runs/<stamp>_<label>.csv  (one row per telemetry message)

SAFETY
  - propeller guard on, nobody in the propeller plane, battery connected last
  - Ctrl+C at any time: throttle 0 + disarm, then the file is saved
  - automatic abort if telemetry stops > 1 s, rpm > --rpm-max, or battery < --vb-min
  - --standalone publishes the twin heartbeat itself with u_limit = --max; never
    run it at the same time as the MATLAB app (two supervisors)
"""
import argparse
import csv
import json
import os
import signal
import threading
import time
from datetime import datetime

import paho.mqtt.client as mqtt

HERE = os.path.dirname(os.path.abspath(__file__))
FIELDS = ["wall_s", "t_rig_s", "seq", "phase", "step_id", "u_target", "u", "u_cmd", "u_limit", "armed",
          "rpm", "vb", "vib", "rho", "temp_c", "press_pa", "hum", "T_g", "tare_n", "twin"]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--asset", default="A2217-01")
    ap.add_argument("--host", default="localhost")
    ap.add_argument("--port", type=int, default=1883)
    ap.add_argument("--levels", default="0.20,0.30,0.40,0.50,0.60", help="throttle levels (0-1)")
    ap.add_argument("--max", type=float, default=0.60, help="hard throttle cap for this run")
    ap.add_argument("--hold", type=float, default=8.0, help="seconds per level")
    ap.add_argument("--coast", type=float, default=5.0, help="seconds of coast-down after each repeat")
    ap.add_argument("--repeats", type=int, default=3)
    ap.add_argument("--rpm-max", type=float, default=9000)
    ap.add_argument("--vb-min", type=float, default=10.5)
    ap.add_argument("--label", default="sweep")
    ap.add_argument("--standalone", action="store_true")
    ap.add_argument("--log-only", type=float, default=0, help="record N seconds, send no commands")
    ap.add_argument("--settle", type=float, default=20.0,
                    help="hands-off seconds before the load cell is zeroed (0 = no zeroing)")
    a = ap.parse_args()

    levels = [min(float(x), a.max) for x in a.levels.split(",")]
    base = f"uavtwin/{a.asset}"
    out_dir = os.path.normpath(os.path.join(HERE, "..", "data", "rig_runs"))
    os.makedirs(out_dir, exist_ok=True)
    path = os.path.join(out_dir, f"{datetime.now():%Y%m%d_%H%M%S}_{a.label}.csv")

    state = {"phase": "idle", "step_id": 0, "u_target": 0.0, "last_rx": 0.0, "armed": False, "abort": ""}
    lock = threading.Lock()
    f = open(path, "w", newline="")
    w = csv.DictWriter(f, fieldnames=FIELDS, extrasaction="ignore")
    w.writeheader()
    t0 = time.time()

    def on_msg(cli, ud, msg):
        try:
            d = json.loads(msg.payload)
        except ValueError:
            return
        with lock:
            state["last_rx"] = time.time()
            state["armed"] = bool(d.get("armed", False))
            row = {"wall_s": round(time.time() - t0, 3), "t_rig_s": (d.get("t_ms") or 0) / 1000,
                   "phase": state["phase"], "step_id": state["step_id"], "u_target": state["u_target"]}
            for k in ("seq", "u", "u_cmd", "u_limit", "armed", "rpm", "vb", "vib", "rho",
                      "temp_c", "press_pa", "hum", "T_g", "tare_n", "twin"):
                v = d.get(k)
                row[k] = "" if v is None else v
            w.writerow(row)
            rpm, vb = d.get("rpm"), d.get("vb")
            if rpm is not None and rpm > a.rpm_max:
                state["abort"] = f"rpm {rpm:.0f} > {a.rpm_max:.0f}"
            if vb is not None and state["phase"] == "steady" and d.get("u", 0) > 0.1 and vb < a.vb_min:
                state["abort"] = f"battery {vb:.2f} V < {a.vb_min} V"

    cli = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=f"sweep-{a.asset}")
    cli.on_message = on_msg
    cli.connect(a.host, a.port, keepalive=10)
    cli.subscribe(f"{base}/telemetry", qos=0)
    cli.loop_start()

    def cmd(u, arm):
        cli.publish(f"{base}/cmd", json.dumps({"throttle": round(u, 3), "arm": arm}), qos=1)

    stop_hb = threading.Event()
    if a.standalone:
        def heartbeat():
            while not stop_hb.is_set():
                cli.publish(f"{base}/twin", json.dumps({"u_limit": a.max, "status": "CALIBRATION"}), qos=0)
                time.sleep(0.2)
        threading.Thread(target=heartbeat, daemon=True).start()

    def safe_stop(reason):
        cmd(0.0, False)
        time.sleep(0.3)
        print(f"\nSTOPPED: {reason}", flush=True)

    signal.signal(signal.SIGINT, lambda *_: state.__setitem__("abort", "Ctrl+C"))

    def wait(secs):
        end = time.time() + secs
        while time.time() < end:
            if state["abort"]:
                raise RuntimeError(state["abort"])
            if a.log_only == 0 and state["phase"] != "idle" and time.time() - state["last_rx"] > 1.0:
                raise RuntimeError("telemetry lost > 1 s")
            time.sleep(0.05)

    try:
        print(f"Logging to {path}", flush=True)
        wait(2.0)
        if state["last_rx"] == 0:
            raise RuntimeError("no telemetry: is the rig (or emulator) online?")
        if a.log_only:
            state["phase"] = "log"
            print(f"Recording {a.log_only:.0f} s (no commands sent)...", flush=True)
            wait(a.log_only)
        else:
            if a.settle > 0:
                print(f"Hands off the rig: settling {a.settle:.0f} s, then zeroing the load cell...", flush=True)
                state["phase"] = "settle"
                wait(a.settle)
                cli.publish(f"{base}/cmd", json.dumps({"throttle": 0.0, "tare": True}), qos=1)
                wait(2.5)                                          # HX711 tare(10) takes ~1 s at 10 Hz
                state["phase"] = "zero"
                wait(3.0)                                          # zero-thrust baseline after tare
            cmd(0.0, True)
            for _ in range(50):
                if state["armed"]:
                    break
                time.sleep(0.1)
            if not state["armed"]:
                raise RuntimeError("rig did not arm (twin heartbeat alive? throttle at 0?)")
            print(f"Armed. Levels {levels} x {a.repeats}, hold {a.hold:.0f} s, cap {a.max:.2f}", flush=True)
            for r in range(a.repeats):
                order = levels if r % 2 == 0 else list(reversed(levels))     # up, down, up: shows hysteresis/heating
                for u in order:
                    with lock:
                        state["phase"], state["step_id"], state["u_target"] = "steady", state["step_id"] + 1, u
                    cmd(u, True)
                    print(f"  repeat {r + 1}  step {state['step_id']:2d}  u = {u:.2f}", flush=True)
                    wait(a.hold)
                with lock:
                    state["phase"], state["step_id"], state["u_target"] = "coast", state["step_id"] + 1, 0.0
                cmd(0.0, True)
                print(f"  repeat {r + 1}  coast-down", flush=True)
                wait(a.coast)
            state["phase"] = "idle"
            safe_stop("sweep complete")
    except RuntimeError as e:
        safe_stop(str(e))
    finally:
        stop_hb.set()
        time.sleep(0.3)
        cli.loop_stop()
        cli.disconnect()
        with lock:
            f.close()
        print(f"Saved {path}", flush=True)


if __name__ == "__main__":
    main()
