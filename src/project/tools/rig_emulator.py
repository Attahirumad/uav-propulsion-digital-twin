"""Software stand-in for the ESP32 rig: same MQTT topics, same JSON, same
safety logic (arm at zero throttle, twin heartbeat failsafe, limit, slew).
Use it to test the live twin before the battery arrives, or to replay a fault.

    python tools/rig_emulator.py [--asset A2217-01] [--host localhost]

Fault injection (emulator only) on uavtwin/<asset>/sim, e.g.
    {"theta": 0.85}        propeller damage: CT and CP x0.85
    {"imbalance": 4}       1x vibration x4 (loose adapter / bent shaft)
    {"vb_drop": 0.6}       battery sags 0.6 V
    {"drop": 0.2}          20 % FC-51 samples lost
    {"reset": true}
"""
import argparse
import json
import math
import os
import random
import threading
import time

import numpy as np
import paho.mqtt.client as mqtt

HERE = os.path.dirname(os.path.abspath(__file__))
PARAMS = os.path.join(HERE, "..", "data", "params.json")


def load_params():
    with open(PARAMS) as f:
        return json.load(f)


class Plant:
    """Motor-propeller physics (same equations as motor_prop_twin.slx)."""

    def __init__(self, P):
        self.P = P
        self.w = 0.0          # rad/s
        self.i = 0.0          # A
        self.theta = 1.0
        self.rpm_tab = np.array(P["rpm_tab"], float)
        self.ct_tab = np.array(P["CT_tab"], float)
        self.cp_tab = np.array(P["CP_tab"], float)

    def coeffs(self, w):
        rpm = min(max(w * 60 / (2 * math.pi), self.rpm_tab[0]), self.rpm_tab[-1])
        return float(np.interp(rpm, self.rpm_tab, self.ct_tab)), float(np.interp(rpm, self.rpm_tab, self.cp_tab))

    def step(self, dt, u, vb_oc, rho):
        P = self.P
        # current is quasi-steady (L/R ~ 0.2 ms), rotor integrated at 2 ms
        nsub = max(1, int(math.ceil(dt / 2e-3)))
        h = dt / nsub
        for _ in range(nsub):
            _, cp = self.coeffs(self.w)
            n2 = (self.w / (2 * math.pi)) ** 2
            q = self.theta * P["cP_fac"] * cp / (2 * math.pi) * rho * n2 * P["D_p"] ** 5
            self.i = max(0.0, (u * vb_oc - P["ke"] * self.w) / (P["R_m"] + u * u * P["R_b"]))
            dw = (P["kt"] * self.i - q - P["B_v"] * self.w) / P["J_r"]
            self.w = max(0.0, self.w + h * dw)
        ct, _ = self.coeffs(self.w)
        thrust = self.theta * P["cT_fac"] * ct * rho * (self.w / (2 * math.pi)) ** 2 * P["D_p"] ** 4
        return thrust


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--asset", default="A2217-01")
    ap.add_argument("--host", default="localhost")
    ap.add_argument("--port", type=int, default=1883)
    ap.add_argument("--rate", type=float, default=20.0)
    ap.add_argument("--no-loadcell", action="store_true")
    ap.add_argument("--drift", type=float, default=0.0, help="load cell zero drift, g/s (tests drift removal)")
    # hidden "truth" that differs from the twin's datasheet model, to test calibration
    ap.add_argument("--ct-fac", type=float, default=1.0, help="true thrust coefficient / model")
    ap.add_argument("--cp-fac", type=float, default=1.0, help="true power coefficient / model")
    ap.add_argument("--j-fac", type=float, default=1.0, help="true rotor inertia / model")
    ap.add_argument("--kv-fac", type=float, default=1.0, help="true Kv / datasheet Kv")
    ap.add_argument("--no-prop", action="store_true", help="motor without propeller")
    a = ap.parse_args()

    P = load_params()
    P["cT_fac"] *= 0.0 if a.no_prop else a.ct_fac
    P["cP_fac"] *= 0.0 if a.no_prop else a.cp_fac
    P["J_r"] *= a.j_fac if not a.no_prop else 0.15          # bell only, no prop inertia
    P["ke"] /= a.kv_fac
    P["kt"] /= a.kv_fac
    plant = Plant(P)
    base = f"uavtwin/{a.asset}"
    st = dict(u_cmd=0.0, u_limit=0.30, armed=False, last_twin=0.0, status="UNKNOWN",
              imbalance=1.0, vb_drop=0.0, drop=0.01, vb0=11.4, rho=1.18, zero=0.0, tare_n=0)
    lock = threading.Lock()

    def on_msg(cli, ud, msg):
        try:
            d = json.loads(msg.payload)
        except ValueError:
            return
        with lock:
            if msg.topic == f"{base}/twin":
                st["u_limit"] = float(min(max(d.get("u_limit", st["u_limit"]), 0), 1))
                st["status"] = d.get("status", st["status"])
                st["last_twin"] = time.time()
            elif msg.topic == f"{base}/cmd":
                st["u_cmd"] = float(min(max(d.get("throttle", st["u_cmd"]), 0), 1))
                if "arm" in d:
                    twin_alive = (time.time() - st["last_twin"]) < 1.0
                    if d["arm"] and not st["armed"] and st.get("u_app", 0) < 0.02 and twin_alive:
                        st["armed"] = True
                    if not d["arm"]:
                        st["armed"] = False
                if d.get("tare") and not st["armed"] and st.get("u_app", 0) < 0.02:
                    st["zero"], st["tare_n"] = st.get("T_raw", 0.0), st["tare_n"] + 1
            elif msg.topic == f"{base}/sim":
                if d.get("reset"):
                    plant.theta, st["imbalance"], st["vb_drop"], st["drop"] = 1.0, 1.0, 0.0, 0.01
                plant.theta = float(d.get("theta", plant.theta))
                st["imbalance"] = float(d.get("imbalance", st["imbalance"]))
                st["vb_drop"] = float(d.get("vb_drop", st["vb_drop"]))
                st["drop"] = float(d.get("drop", st["drop"]))
                print(f"[fault] theta={plant.theta:.2f} imbalance={st['imbalance']:.1f} "
                      f"vb_drop={st['vb_drop']:.2f} drop={st['drop']:.2f}", flush=True)

    cli = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=f"emu-{a.asset}")
    cli.will_set(f"{base}/status", "offline", qos=1, retain=True)
    cli.on_message = on_msg
    cli.on_connect = lambda c, u, f, rc, p=None: (c.subscribe([(f"{base}/cmd", 1), (f"{base}/twin", 1), (f"{base}/sim", 1)]),
                                                 c.publish(f"{base}/status", "online", qos=1, retain=True))
    cli.connect(a.host, a.port, keepalive=10)
    cli.loop_start()
    print(f"Rig emulator {a.asset} -> {a.host}:{a.port}  ({a.rate:.0f} Hz)"
          f"  truth: ct x{a.ct_fac} cp x{a.cp_fac} J x{a.j_fac} Kv x{a.kv_fac}{'  NO PROP' if a.no_prop else ''}", flush=True)

    dt = 1.0 / a.rate
    u_app, seq, t0 = 0.0, 0, time.time()
    next_t = time.time()
    while True:
        with lock:
            alive = (time.time() - st["last_twin"]) < 1.0
            if st["armed"] and not alive:
                st["armed"], st["u_cmd"] = False, 0.0
                print("[failsafe] twin heartbeat lost -> disarmed", flush=True)
            target = min(st["u_cmd"], st["u_limit"]) if (st["armed"] and alive) else 0.0
            u_app += max(-10 * dt, min(target - u_app, 1.0 * dt))
            st["u_app"] = u_app
            imb, vdrop, pdrop, rho = st["imbalance"], st["vb_drop"], st["drop"], st["rho"]
        # slow battery discharge while spinning (~0.15 V per minute at mid throttle)
        st["vb0"] = max(10.6, st["vb0"] - 0.0025 * u_app * dt * 60 / 60)
        vb_oc = st["vb0"] - vdrop
        thrust = plant.step(dt, u_app, vb_oc, rho)
        rpm = plant.w * 60 / (2 * math.pi)
        st["T_raw"] = thrust / 9.80665 * 1000 + a.drift * (time.time() - t0)
        vb_term = vb_oc - P["R_b"] * u_app * plant.i
        wk = plant.w / 1000.0
        vib = 0.35 + 2.0 * imb * wk * wk + random.gauss(0, 0.08)
        rpm_m = 0.0 if rpm < 300 else rpm + random.gauss(0, 25)
        msg = {
            "asset": a.asset, "seq": seq, "t_ms": int((time.time() - t0) * 1000),
            "u": round(u_app, 4), "u_cmd": st["u_cmd"], "u_limit": st["u_limit"], "armed": st["armed"],
            "rpm": None if random.random() < pdrop else round(rpm_m, 1),
            "vb": round(vb_term + random.gauss(0, 0.03), 3),
            "vib": round(max(vib, 0.0), 3),
            "temp_c": 31.0, "press_pa": 100800.0, "hum": 45.0, "rho": round(rho + random.gauss(0, 0.002), 4),
            "T_g": None if a.no_loadcell else round(st["T_raw"] - st["zero"] + random.gauss(0, 5), 1),
            "tare_n": st["tare_n"],
            "twin": st["status"], "source": "emulator",
        }
        cli.publish(f"{base}/telemetry", json.dumps(msg), qos=0)
        seq += 1
        next_t += dt
        time.sleep(max(0.0, next_t - time.time()))


if __name__ == "__main__":
    main()
