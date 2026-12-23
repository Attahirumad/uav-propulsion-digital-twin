# A2217 / 1045 Propulsion Digital Twin (AE 541 capstone)

**Asset:** one bench motor–propeller unit (A2217/8T 1100KV, 1045 prop, Skywalker 40A V2, 3S).
**Decision it supports:** *Is this propulsion unit fit to fly, and what throttle limit applies today?*
**What it predicts that nobody measures:** thrust, motor current, shaft torque, electrical power, propeller health θ, and the thrust margin. It uses only rpm, voltage, air density and vibration.

```
ESP32 rig ──telemetry 20 Hz──▶ MQTT ──▶ Twin (EKF + GPR surrogate + health) ──▶ App (3D, KPIs)
    ▲                                              │
    └──────────── throttle limit / status 5 Hz ◀───┘   (rig disarms if the twin is silent > 1 s)
```

## Quick start

```matlab
cd src/project   % from the repository root
start_twin
```
- **Virtual rig:** choose a scenario and press **Start run**. Simulink plays the rig.
- **Live rig:** first run `python tools/start_broker.py`, then `python tools/rig_emulator.py` (or power the ESP32). Choose *Live rig (MQTT)*, press Start, ARM at 0 %, then raise the throttle.

## Folder map
| Folder | Contents |
|---|---|
| `model/` | `params_A2217_1045.m`, Simulink builders (`motor_prop_twin.slx`, `motor_prop_twin_3d.slx` with Simscape Multibody), `doe_run.m`, `surrogate_fit.m`, `MotorEKF.m`, `TwinCore.m`, `virtual_rig.m`, tests |
| `doe/` | 100-case LHS training and 30-case validation tables, `surrogate.mat`, metrics, plots |
| `cad/` | `rig_cad.py` (CadQuery source). `print/stl` + `print/step` hold the printed parts. `assembly/rig_assembly.step` is the full coloured rig. `assembly/multibody/` holds the Simscape bodies |
| `app/` | `PropulsionTwinApp.m` (operator UI), `rig_draw.m` (3D renderer), smoke tests |
| `firmware/esp32_twin_rig/` | ESP32 sketch (copy `secrets.h.example` → `secrets.h`) |
| `tools/` | `start_broker.py` (local MQTT), `rig_emulator.py` (software rig + fault injection) |
| `results/` | Day-1 checks, offline twin scenarios, CAD renders, app screenshots |
| `docs/WIRING.md` | pin map, power-up order, bench calibration |

## Rebuild everything from source
```matlab
cd model
run_day1_checks          % physics model + checks
doe_run                  % 130 Simulink runs (~20 s)
surrogate_fit            % GPR vs quadratic, validation
test_twin_offline        % EKF + health on 5 fault scenarios
build_3d_model           % Simscape Multibody 3D model
export_params_json       % parameters for the Python emulator
```
```bash
python cad/rig_cad.py    # regenerate all STEP / STL
```

## Printing
PETG (or PLA+ for the electronics box), 0.2 mm layers, 4 walls, 30 % gyroid. Every part fits a 220 × 220 mm bed.
| Part | Qty | Orientation |
|---|---|---|
| base_plate | 1 | flat, top face up |
| load_cell_tower | 1 | flange down |
| motor_carriage | 1 | lying on its −X (motor) face |
| guard_quadrant_x4 | 4 | grid face down |
| guard_stand | 1 | foot down |
| electronics_box / electronics_lid | 1 / 1 | open side up / flat |
| esc_cradle | 1 | flat |

Hardware: M4×20 (8), M3×12 (16) + nuts, 5 kg bar load cell + HX711, zip ties, reflective tape.

## Assumptions still to calibrate on the rig
Rotor inertia J, winding inductance L, battery and wiring resistance R_b, and whether the propeller really matches the APC 10×4.7 data. The load cell exists to validate the thrust estimate on the bench. It is **not** an input to the twin.
