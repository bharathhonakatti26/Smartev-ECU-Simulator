# SmartEV Challenge: 70-Second Drive — Engineering Report

## 1. System Architecture

```mermaid
flowchart LR
    SC["scenario.csv"] --> CH["Sensor Child (fork)"]
    CH -->|"CAN Frames + 0x7FF Tick Barrier (pipe)"| CAN["can_bus.c (Dispatch Table + SecOC/IDS)"]
    CH -->|"UDP 127.0.0.1:5555"| V2V["poll_v2v()"]
    CAN --> SCH["Cooperative Scheduler (1s / 5s)"]
    V2V --> SCH
    SCH --> CTRL["control.c (FSM + PID + Fusion + SoC)"]
    SCH --> NAV["nav.c (8x8 A* + gps.csv)"]
    SCH --> DIAG["diag.c (Thermal + DTC List + OBD-II)"]
    SCH --> UI["ui_and_bb.c (Dashboard + blackbox.csv)"]
```

---

## 2. Requirement, Function & Test Result Traceability Table

| Requirement | Implementation (File & Function) | Test / Verification Result |
| :--- | :--- | :--- |
| **Build Rules: Linux C, `fork()` + `pipe()`, UDP V2V, cooperative scheduler, signal-safe cleanup** | [main.c](file:///c:/Users/bhara/Desktop/C%20automotive%20program/Project/SmartEV/main.c): `run_sensor_child()`, `setup_v2v_receiver()`, `poll_v2v()`, `SCHEDULER[]`, `handle_sig()`, `CAN_ID_TICK_END` (`0x7FF`) | Child & parent synchronize deterministically on `0x7FF` per tick; `SIGINT`/`SIGTERM` cleanly reaps child and frees DTC list. |
| **Fixed-width types, bit flags, function-pointer dispatch, DTC linked list** | [ev.h](file:///c:/Users/bhara/Desktop/C%20automotive%20program/Project/SmartEV/ev.h), [can_bus.c](file:///c:/Users/bhara/Desktop/C%20automotive%20program/Project/SmartEV/can_bus.c): `CAN_DISPATCH[]`; [diag.c](file:///c:/Users/bhara/Desktop/C%20automotive%20program/Project/SmartEV/diag.c): `DtcNode` | Compiles cleanly with `-std=c11 -Wall -Wextra -Werror -pedantic`. |
| **State priority**: Battery fault > Obstacle > V2V > Low battery > Driver request | [control.c](file:///c:/Users/bhara/Desktop/C%20automotive%20program/Project/SmartEV/control.c): `control_update_state_machine()` | Enforced top-down `if / else if` priority chain across `STATE_CRUISE`, `STATE_SLOW`, `STATE_BRAKE`, `STATE_STOPPED`. |
| **Mission 1 (0 s)**: Wake at 40 km/h, music ON, 5 s dashboard | [control.c](file:///c:/Users/bhara/Desktop/C%20automotive%20program/Project/SmartEV/control.c), [ui_and_bb.c](file:///c:/Users/bhara/Desktop/C%20automotive%20program/Project/SmartEV/ui_and_bb.c): `render_dashboard()` | Reaches `CRUISE` at 40 km/h with `Media=PLAYING`; dashboard prints every 5 s. |
| **Mission 2 (10 s)**: 90 km/h PID (0–100% PWM), >80 km/h warn, 50 Ah / 100 A coulomb count, <20% → 30 km/h cap | [control.c](file:///c:/Users/bhara/Desktop/C%20automotive%20program/Project/SmartEV/control.c): `control_update_pid_and_speed()`, `control_update_battery()` | `WARN_OVERSPEED` asserted >80 km/h; PID anti-windup resets integral on `BRAKE`/`STOPPED`; 21% SoC run (`low_batt.log`) caps speed at 30 km/h once SoC < 20%. |
| **Mission 3 (20–30 s)**: LiDAR (0.04) + Camera (0.16) fusion, TTC < 2.0 s brake + mute + 0.02%/km/h regen | [control.c](file:///c:/Users/bhara/Desktop/C%20automotive%20program/Project/SmartEV/control.c): `control_update_sensors_and_fusion()` | Fused distance = 18.2 m, TTC = 1.82 s < 2.0 s → `BRAKE`, `Media=MUTED`, regen energy recovered, clears at 30 s. Includes 3-sigma sensor disagreement gate (`WARN_SENSOR_MISMATCH`). |
| **Mission 4 (25 s)**: Frame `0x160` closes `(4,7)`, A* replan, `gps.csv` every 5 s | [nav.c](file:///c:/Users/bhara/Desktop/C%20automotive%20program/Project/SmartEV/nav.c): `nav_plan_astar()`, `nav_close_cell()`, `nav_log_gps()` | Initial A* path planned from `(0,0)` to `(7,7)`; replans around `(4,7)` at `t=25`; `gps.csv` logs `time_s,row,col,latitude,longitude` every 5 s. |
| **Mission 5 (35 s)**: V2V `BRAKE` → 20 km/h for 5 s, drop others | [main.c](file:///c:/Users/bhara/Desktop/C%20automotive%20program/Project/SmartEV/main.c): `poll_v2v()` | `BRAKE` sets `STATE_SLOW` (20 km/h) for 5 ticks; `"HELLO_NOISE"` dropped and counted. |
| **Mission 6 (45–65 s)**: Fan 90/80 °C, >60 °C `STOPPED` + `P0A7E`, OBD-II PIDs, clear ≤ 60 °C | [diag.c](file:///c:/Users/bhara/Desktop/C%20automotive%20program/Project/SmartEV/diag.c): `diag_update_thermal()`, `diag_obd_read()`, `diag_clear_dtcs()` | Fan ON at 95 °C, OFF at 78 °C; `STOPPED` + `P0A7E` at 65 °C; clear rejected at 65 °C, accepted at 40 °C, resumes `CRUISE`. |
| **Mission 7 (15–17 s)**: Reject `0x666`, bad len, flood (>5/tick), bad XOR checksum | [can_bus.c](file:///c:/Users/bhara/Desktop/C%20automotive%20program/Project/SmartEV/can_bus.c): `can_validate_and_dispatch()`, `check_flood()` | Rejects `0x666`, bad length on `0x100`, quarantines `0x110` flood (>5 frames), rejects bad checksum, and blocks replay (`seq=7`). |
| **Bonus (+10 pts)**: CSV scenario, live ANSI UI, black-box flight recorder & replay defense | [ui_and_bb.c](file:///c:/Users/bhara/Desktop/C%20automotive%20program/Project/SmartEV/ui_and_bb.c): `scenario_load()`, `render_dashboard(..., true)`, `bb_dump_csv()` | Loads `scenario.csv`, supports `--live` ANSI cockpit, dumps 15-tick `blackbox.csv` on `BRAKE`/`STOPPED`/flood. |
| **Extended Missions 8–13 (72–140 s)**: Rain/Fog (`0x180`), 3-sigma sensor disagreement, Hill climb/regen (`0x1A0`), TPMS (`0x190` / `C0750`), Pedestrian AEB (`0x1C0`), Steer spoof (`0x1D0`), Driver Drowsiness (`0x1B0`) | [can_bus.c](can_bus.c), [control.c](control.c), [scenario.csv](scenario.csv), `scenarios/*.csv` | Rain/fog cap at 50 km/h; 3-sigma gate fails safe to `min(lidar, cam)=15.5 m`; downhill `-11%` boosts regen (`11.287%` total); TPMS `23 PSI` logs `C0750`; pedestrian TTC `1.50 s` brakes; steer `78 deg` blocked; car arrives at `(7,7)`. |
| **3D WebGL Cockpit & Digital Twin**: Offline 3D EV hyper-coupe, spinning wheels, LiDAR fan, rain/fog, V2V waves, thermal smoke, hex cyber-shield, 3D A* city mode & Live Viva Injector | [engine3d.js](engine3d.js), [dashboard.html](dashboard.html), [scenarios_data.js](scenarios_data.js) | Zero external CDNs; runs offline from `file://` with 6 camera presets, 5 switchable scenarios, synthesized EV Web Audio, and interactive chaos injector buttons. |

---

## 3. Surprise Round & Viva Prediction Guide

- **If LiDAR or Camera distance changes (e.g., 22.0 m / 23.0 m at 10 m/s)**: Fused distance = `0.8 * lidar + 0.2 * cam = 22.2 m`, TTC = `2.22 s >= 2.0 s` → car stays in `CRUISE` (no emergency brake). If `|lidar - cam| > 1.34 m`, `WARN_SENSOR_MISMATCH` (`SENS_MIS`) triggers and uses `min(lidar, cam)`.
- **If battery temperature is set to 60.0 °C (boundary)**: Rule is `> 60.0 °C` for fault, so at `60.0 °C` it does **not** trigger `P0A7E` and allows DTC clear (`<= 60.0 °C`).
- **If initial SoC is 21%**: At 100 A (`100 * 10/3600 / 50 * 100 = 0.5556%` per tick), SoC crosses `< 20%` on tick 2, asserting `WARN_LOW_BATTERY` and capping speed at `30 km/h` even when `90 km/h` is requested at `t=10`.
