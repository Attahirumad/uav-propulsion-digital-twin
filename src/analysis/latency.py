"""MQTT timing of the live link (answers interim feedback item 4).

    python src/analysis/latency.py logs                # from the rig logs (no hardware needed)
    python src/analysis/latency.py loopback [--n 2000] # needs the broker: python src/project/tools/start_broker.py

logs:     every telemetry message carries the ESP32 clock (t_rig_s) and the laptop
          arrival time (wall_s). The two clocks are not synchronised, so the absolute
          one-way delay is unknown; what is measurable is the delay ABOVE the fastest
          message (offset minus its lower envelope after removing clock drift), the
          message interval and the loss from the sequence counter.
loopback: publish -> broker -> subscriber round trip on this laptop at 20 Hz with the
          same broker (amqtt) and client (paho) as the twin.
"""
import json
import os
import sys
import threading
import time

import numpy as np

sys.path.insert(0, os.path.dirname(__file__))
from twinlib import MODELS, PROC, load_log, write_csv  # noqa: E402

LOGS = [("20261130_222521_live_thrustcheck.csv", "30 Nov, ESP32, MATLAB twin live"),
        ("20261201_110827_sweep.csv", "1 Dec, ESP32, calibration sweep")]


def from_logs():
    res = {}
    for f, desc in LOGS:
        L = load_log(f)
        w, t, seq = L["wall_s"], L["t_rig_s"], L["seq"]
        ok = np.isfinite(w) & np.isfinite(t) & np.isfinite(seq)
        w, t, seq = w[ok], t[ok], seq[ok]
        o = np.argsort(seq); w, t, seq = w[o], t[o], seq[o]
        off = w - t
        # clock drift: fit a line to the lower envelope (5th percentile in 10 s windows)
        bins = np.arange(t.min(), t.max() + 10, 10)
        tb, ob = [], []
        for a, b in zip(bins[:-1], bins[1:]):
            m = (t >= a) & (t < b)
            if m.sum() > 20:
                tb.append(t[m].mean()); ob.append(np.percentile(off[m], 5))
        p = np.polyfit(tb, ob, 1)
        excess = (off - np.polyval(p, t)) * 1e3
        excess -= np.percentile(excess, 1)
        dseq = np.diff(seq)
        res[f] = dict(desc=desc, messages=int(len(seq)), span_s=float(t[-1] - t[0]),
                      rate_hz=float((len(seq) - 1) / (t[-1] - t[0])),
                      lost=int(np.sum(dseq[dseq > 1] - 1)), loss_pct=float(100 * np.sum(dseq[dseq > 1] - 1) / (seq[-1] - seq[0])),
                      arrival_interval_ms=dict(median=float(np.median(np.diff(w)) * 1e3), p95=float(np.percentile(np.diff(w), 95) * 1e3),
                                               max=float(np.max(np.diff(w)) * 1e3)),
                      excess_delay_ms=dict(median=float(np.median(excess)), p95=float(np.percentile(excess, 95)),
                                           p99=float(np.percentile(excess, 99)), max=float(np.max(excess))),
                      clock_drift_ppm=float(p[0] * 1e6))
        write_csv(os.path.join(PROC, "latency_excess_" + f.replace(".csv", "") + ".csv"),
                  [dict(t_rig_s=float(a), excess_ms=float(b)) for a, b in zip(t, excess)])
        print(desc, json.dumps(res[f], indent=1))
    return res


def loopback(n=2000, host="localhost", port=1883, rate=20.0):
    import paho.mqtt.client as mqtt
    topic = "uavtwin/LATENCY-TEST/ping"
    rtt, got = [], threading.Event()
    sent = {}

    def on_msg(c, ud, m):
        k = int(m.payload.split(b",")[0])
        if k in sent:
            rtt.append((time.perf_counter() - sent.pop(k)) * 1e3)
        if len(rtt) >= n:
            got.set()
    try:
        c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id="latency-test")
    except AttributeError:
        c = mqtt.Client(client_id="latency-test")
    c.on_message = on_msg
    c.connect(host, port)
    c.subscribe(topic, qos=0)
    c.loop_start()
    time.sleep(0.5)
    pad = b"x" * 300          # telemetry JSON is ~300 bytes
    for k in range(n):
        sent[k] = time.perf_counter()
        c.publish(topic, str(k).encode() + b"," + pad, qos=0)
        time.sleep(1 / rate)
    got.wait(5)
    c.loop_stop(); c.disconnect()
    r = np.array(rtt)
    out = dict(n_sent=n, n_received=len(r), median_ms=float(np.median(r)), p95_ms=float(np.percentile(r, 95)),
               p99_ms=float(np.percentile(r, 99)), max_ms=float(r.max()), mean_ms=float(r.mean()))
    write_csv(os.path.join(PROC, "latency_loopback.csv"), [dict(rtt_ms=float(x)) for x in r])
    print("loopback", json.dumps(out, indent=1))
    return out


if __name__ == "__main__":
    path = os.path.join(MODELS, "latency.json")
    R = json.load(open(path)) if os.path.exists(path) else {}
    if len(sys.argv) > 1 and sys.argv[1] == "loopback":
        R["loopback"] = loopback(n=int(sys.argv[3]) if len(sys.argv) > 3 else 2000)
    else:
        R["logs"] = from_logs()
    json.dump(R, open(path, "w"), indent=2)
