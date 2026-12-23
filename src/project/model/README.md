# Motor–propeller physics model (Day 1 / M1)

A2217/8T 1100KV + 1045 prop + Skywalker 40A V2 on 3S, static bench conditions.

| File | Purpose |
|---|---|
| `params_A2217_1045.m` | All parameters with source (datasheet / derived / ASSUMPTION) |
| `push_params.m` | Copies parameters to the base workspace for Simulink |
| `build_motor_prop_model.m` | Builds `motor_prop_twin.slx` from code (reproducible) |
| `run_day1_checks.m` | Builds, simulates, checks, writes `../results/day1/` |

Run from this folder in MATLAB:

```matlab
run_day1_checks
```

To open the model by hand: `push_params(params_A2217_1045()); u_in=[0 0.5]; t_stop=2; open_system('motor_prop_twin')`.

## Equations (Gauthier et al. 2023, viscous friction kept)

    Vm      = u*Vb - u^2*Rb*i          ESC average model
    L di/dt = Vm - R*i - ke*w          motor current >= 0 (brake disabled, no regen)
    J dw/dt = kt*i - Q_aero - B*w
    T       = CT(rpm)*rho*n^2*D^4      UIUC APC SF 10x4.7 static table
    Q_aero  = CP(rpm)/(2pi)*rho*n^2*D^5

`cT_fac`, `cP_fac` are propeller health multipliers (1 = healthy) for later fault/DOE studies.
