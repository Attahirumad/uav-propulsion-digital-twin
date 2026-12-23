# Digital twin of a UAV motor–propeller unit

**Is this propeller fit to fly today?** A two-way digital twin that checks a small UAV propulsion unit
in about 5 seconds at 10 % throttle, tells a propeller fault from a motor fault, and commands the real rig back.

![Bench rig and live dashboard](report/figures/rig_photo.jpg)

**[Ahmad Adeiza Attahiru](https://github.com/Attahirumad) · [Ismail Musa](https://github.com/IsmailM01)**, AE 541 Digital Twin, KFUPM, Fall 2026. Instructor: Dr. Mohammad Irfan Alam.
Gold award, best project for twin innovation, course expo, 2 December 2026.

Full report: [`Team08_Final_Report.pdf`](Team08_Final_Report.pdf) (public version: signatures and student IDs removed).

## How it works

An ESP32 on the bench rig (A2217 1100KV motor, 1045 propeller, 40 A ESC, 3S LiPo) streams speed, voltage, thrust,
air density and vibration over MQTT at 20 Hz. A Python twin compares thrust per rpm² (propeller) and speed per volt
(motor) with a learned healthy reference, then sends back a throttle command and a heartbeat. The rig disarms if the
twin goes silent for 1 s. A MATLAB twin (calibrated Simulink physics, GP surrogate, EKF) was used for calibration
and for the identifiability study.

![Dashboard flagging a taped propeller](report/figures/dashboard_anomaly.png)

## Main results (all measured on the rig)

| Result | Value |
|---|---|
| Labelled blind checks | 8 of 8 correct: healthy 0.97–1.06, taped blade 1.18–1.35 |
| Thrust error, five healthy runs at 10 % throttle | 2.3 g RMSE |
| Thrust error at another pack voltage (11.5 V) | 3.3 g RMSE, only n = 2 steps, so indicative |
| Thrust error outside the fitted range (50–60 % throttle) | 90 g RMSE: the model does not extrapolate upwards |
| Speed-only Kalman filter with a wrong Kv, Rm or CP | health estimate shifts by 4–28 %; the thrust-based one does not |
| MQTT link | 0 of 4115 messages lost |

**Limits:** one rig, one propeller type, and one fault (tape on a blade, not real damage). See Sec. VII of the report.

**Safety:** a spinning 10-inch propeller can cause serious injury. Use a guard, clamp the rig, and take the propeller
off for first power-up and ESC calibration.

## Layout

| Folder | Content |
|---|---|
| `data/raw/rig_runs/` | every rig log as recorded (never edited) + first-spin serial log |
| `data/raw/doe/` | DOE designs, Simulink results, GP test predictions |
| `data/raw/literature/` | UIUC APC SF 10×4.7 static data, `SOURCES.md` |
| `data/processed/` | outputs of `src/analysis/` (steady steps, train/test split, θ, latency, timing) |
| `data/data_dictionary.md` | every column of every file |
| `models/` | `params.json` (datasheet), `params_calibrated.json` (deployed), `surrogate.mat`, `healthy_prop.json`, analysis results (`sysid_results.json`, `identifiability.json`, `latency.json`) |
| `src/project/` | the working project tree, kept intact so its relative paths work |
| `src/analysis/` | analyses for the final report |
| `figures/make_figures.py` | regenerates every data figure of the report into `figures/out/` |
| `notebooks/` | `01_validation_walkthrough.ipynb`: main validation, top to bottom, from the raw logs |
| `report/` | LaTeX source of the final report (`Team08_Final_Report.tex`, `new-aiaa.cls`, `figures/`); build with `pdflatex` twice |

### Mapping to the course structure (expectations, Sec. 7)

The working project tree is kept intact under `src/project/` because its MATLAB and Python files
find each other by relative path. Each required folder maps to ours as follows:

| Course folder | In this package |
|---|---|
| `src/acquisition/` | `src/project/firmware/` (ESP32 rig firmware, sensor check, HX711 calibration), `src/project/tools/rig_sweep.py`, `serial_watch.py`, `start_broker.py` |
| `src/modelling/` | `src/project/model/` (Simulink build, `motor_steady.m`, calibration, DOE, `surrogate_fit.m`), `src/project/doe/`, `src/analysis/` (system ID, held-out validation, identifiability, timing, latency) |
| `src/twin/` | `src/project/tools/twin_dashboard.py` (deployed thrust-hold twin), `src/project/model/TwinCore.m`, `MotorEKF.m`, `src/project/start_twin.m`, `src/project/tools/rig_emulator.py` |
| `src/dashboard/` | `src/project/tools/dashboard/` (web UI served by `twin_dashboard.py`), `src/project/app/PropulsionTwinApp.m` (MATLAB app) |
| `notebooks/` | `notebooks/01_validation_walkthrough.ipynb` |
| `figures/` | `figures/make_figures.py` → `figures/out/` |
| `data/`, `models/` | as in the table above |
| CAD | `src/project/cad/` (CadQuery sources, STEP/STL) |

## Train / test split (exact)

- Train: `20261201_110827_sweep.csv`, 20/30/40 % steps (9 steps, 12.4 V) → `data/processed/steps_train_1Dec_20-40pct.csv`
- Test V (other pack voltage, 11.5 V): `20261130_222521_live_thrustcheck.csv` → `steps_testV_30Nov_11V.csv`
- Test U (50–60 %): same sweep → `steps_testU_1Dec_50-60pct.csv`
- Test 10 (n = 5 healthy 10 % runs): the 21:26 reference-learning run (sets the twin's k_h; not used to fit the model) + the four healthy blind checks, from `checks_10pct_labelled.csv` (all 9 labelled runs; labels from the team run log)
- Note: Test V is only n = 2 steady steps from one run, so its 3.3 g RMSE is indicative only.

## Reproduce the report (no hardware)

Run from the package root; no path needs editing.
```
pip install -r requirements.txt
python src/analysis/sysid_validation.py      # Tables 3, 4, 6; train/test split files in data/processed/
python src/analysis/ekf_identifiability.py   # Table 5 (EKF with wrong Kv / Rm / CP)
python src/analysis/latency.py logs          # link delay and loss from the logs (Table 7, Fig. 10b)
python figures/make_figures.py               # Figs. 3-10 -> figures/out/*.pdf, *.png
cd notebooks && jupyter nbconvert --to notebook --execute --inplace 01_validation_walkthrough.ipynb
```
Tested on 14 Dec 2026 on a clean copy of this folder with a fresh Python 3.10.11 virtual environment
built only from `requirements.txt`: all commands ran without changes, and every regenerated file in
`data/processed/` and `models/` was byte-identical to the one shipped.

Optional, measured on the laptop:
```
cd src/analysis
matlab -batch "matlab_timing('../project/model','../../data/processed/matlab_timing.csv')"
python src/project/tools/start_broker.py     # then, in a second terminal:
python src/analysis/latency.py loopback
```

## Run the twin

```
python src/project/tools/start_broker.py          # MQTT broker on :1883
python src/project/tools/twin_dashboard.py        # twin + web dashboard on http://localhost:8080
python src/project/tools/rig_emulator.py          # software rig if no hardware (results are emulation, not data)
```
MATLAB twin: open MATLAB in `src/project/` and run `start_twin`.
Firmware: copy `src/project/firmware/esp32_twin_rig/secrets.h.example` to `secrets.h`, fill in Wi-Fi and broker,
then build with Arduino CLI (ESP32 core). Remove the propeller for first power-up and ESC calibration.

## Environment

Windows 11 Home, Intel i5-10300H, 16 GB. MATLAB R2025b (Simulink, Statistics and Machine Learning Toolbox).
Python 3.10.11. Arduino CLI + Espressif ESP32 core; libraries PubSubClient, ArduinoJson, Adafruit BMP280/BME280, HX711 (bogde).

## Credits

UIUC Propeller Data Site (Brandt & Selig) for the APC SF 10×4.7 static data. Third-party code only through the libraries above.
AI assistance (Claude, Anthropic) was used for code and writing; see Appendix G of the report. All data were measured on the rig.


## License

- **Code** (`src/`, `figures/make_figures.py`, `notebooks/`): MIT, see [`LICENSE`](LICENSE).
- **Report** (`Team08_Final_Report.pdf`, and the text, photos and figures in `report/`): © 2026 Ahmad Adeiza Attahiru and Ismail Musa, all rights reserved.
- **Third-party material** keeps its own terms: the UIUC propeller data (`prop_apcsf_10x4.7_static.csv`, see `SOURCES.md`) and the AIAA LaTeX class (`report/new-aiaa.cls`).
