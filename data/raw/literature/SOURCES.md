# Data sources

| File | Content | Source |
|---|---|---|
| prop_apcsf_10x4.7_static.csv | Static CT, CP vs rpm, APC Slow Flyer 10x4.7 (closest published match to a generic 1045) | UIUC Propeller Database Vol. 1, file `apcsf_10x4.7_static_kt0835.txt` — https://m-selig.ae.illinois.edu/props/volume-1/data/apcsf_10x4.7_static_kt0835.txt |
| ../A2217-8T_1100KV_Motor_Datasheet.pdf | Kv, R, no-load current, max current, mass | Compiled retailer listings (see PDF note) |
| ../ESC 40A.pdf | Skywalker 40A V2: 40 A cont / 60 A peak, 3–4S, default throttle 1100–1940 us | Hobbywing user manual |

Convention: T = CT*rho*n^2*D^4, Q = CP/(2*pi)*rho*n^2*D^5, n in rev/s.
