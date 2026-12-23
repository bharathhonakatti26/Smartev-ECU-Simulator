# SmartEV ECU Simulator (`smartev-ecu-simulator`)

A Linux C11 **Electric Vehicle Electronic Control Unit (ECU)** & **CAN/V2V Intrusion Detection System (IDS)** simulator built for the **SmartEV Challenge (PES University)**, complete with an offline **3D WebGL Digital Twin Cockpit** (`dashboard.html`).

---

## Quick Start (One Single Command!)

Runs **everything** end-to-end: fixes permissions, compiles C11 cleanly, runs `./test_suite.sh`, regenerates all 5 scenario datasets directly from the real C binary, runs the simulation, and **automatically opens the 3D WebGL Cockpit (`dashboard.html`)**:

```bash
chmod +x E2E_Pipeline.sh && ./E2E_Pipeline.sh
```

Other one-command options:
```bash
./E2E_Pipeline.sh 21                  # Low-battery (<20%) proof + opens 3D cockpit
./E2E_Pipeline.sh 80 classic          # Original 0–70s PESU challenge + opens 3D cockpit
./E2E_Pipeline.sh 80 cyber --live     # Cyber Warfare with live ANSI + OBD-II terminal UI
./E2E_Pipeline.sh 80 monsoon          # Monsoon Night preset + opens 3D cockpit
./E2E_Pipeline.sh 21 limp             # Low Battery Limp-Home preset + opens 3D cockpit
```

---

## Step-by-Step Commands to Run (One by One)

> **Note:** The C simulator uses Linux POSIX APIs (`fork`, `pipe`, `poll`, UDP sockets). On Windows, run these commands inside **Ubuntu / WSL**.

### Step 1: Open WSL (Windows users only)
```powershell
wsl
```

### Step 2: Install build tools (first time only)
```bash
sudo apt update
sudo apt install -y gcc make
```

### Step 3: Go to the project folder
If you already have the folder locally (Windows path inside WSL):
```bash
cd /mnt/c/Users/bhara/PROJECT/Smartev-ECU-Simulator
```
Or clone fresh from GitHub:
```bash
git clone https://github.com/Bharath-2005-07/smartev-ecu-simulator.git
cd smartev-ecu-simulator
```

### Step 4: Fix line endings (only if copied from Windows) & grant execute permissions
```bash
sed -i 's/\r$//' run.sh test_suite.sh
chmod +x run.sh test_suite.sh
```

### Step 5: Compile cleanly with strict warnings (`-Wall -Wextra -Werror -pedantic`)
```bash
make clean
make
```
*(No `make`? Compile manually:)*
```bash
gcc -std=c11 -Wall -Wextra -Werror -pedantic -O2 main.c can_bus.c control.c nav.c diag.c ui_and_bb.c -lm -o smartev
```

### Step 6: Run the default 140s Extended Drive (Missions 1–13)
```bash
./run.sh
```

### Step 7: Run with the Live Color ANSI Cockpit & OBD-II Readout in terminal
```bash
./run.sh 80 --live
```

### Step 8: Run the Low-Battery (<20% SoC) Speed-Cap Proof
```bash
./run.sh 21
```

### Step 9: Run any Scenario Preset individually
```bash
# Original PES University 0–70s grading scenario
./run.sh 80 --scenario=scenarios/classic_70s.csv

# Cyber Warfare IDS stress test (flood, checksum, replay, steer/diag spoof, V2V flood)
./run.sh 80 --scenario=scenarios/cyber_warfare.csv

# Monsoon Night (rain, fog, 3-sigma sensor mismatch, TPMS C0750, pedestrian AEB, drowsy)
./run.sh 80 --scenario=scenarios/monsoon_night.csv

# Low Battery Limp-Home & Alpine Regen Descent (starts at 21% SoC)
./run.sh 21 --scenario=scenarios/low_battery_limp.csv
```
*(Tip: add `--live` after any preset command to watch it live in color, e.g.:)*
```bash
./run.sh 80 --live --scenario=scenarios/cyber_warfare.csv
```

### Step 10: Run the full automated verification test suite
```bash
./test_suite.sh
```

### Step 11: Inspect the generated output & logs
```bash
# Full simulation log
cat output.log

# GPS route coordinates logged every 5 seconds
cat gps.csv

# 15-tick black-box flight recorder snapshots (dumped on BRAKE/STOPPED/FLOOD)
cat blackbox.csv

# Previously archived logs kept by run.sh
ls -la logs/
```

### Step 12: Open the 3D WebGL Digital Twin Cockpit (NO server needed!)
- **From Windows File Explorer**: Double-click `dashboard.html` (opens in Chrome / Edge / Firefox offline).
- **From Windows PowerShell**:
  ```powershell
  start C:\Users\bhara\PROJECT\Smartev-ECU-Simulator\dashboard.html
  ```
- **From WSL**:
  ```bash
  explorer.exe dashboard.html
  ```
- **From Linux Desktop**:
  ```bash
  xdg-open dashboard.html
  ```
After any `./run.sh` run, press **F5 / Refresh** in the browser to load the updated `telemetry_data.js`.

### Step 13: Clean build artifacts (optional)
```bash
make clean
```

---

## 3D Cockpit Controls Quick Guide

| Control | What It Does |
| :--- | :--- |
| **Scenario Dropdown** | Switches between all 5 presets (`Extended 140s`, `Classic 70s`, `Cyber Warfare`, `Monsoon Night`, `Low Battery Limp`) |
| **3D A\* City / 3D Highway** | Toggle between the full **8×8 A\* City** (car turns corners & U-turns on exact route) and **3D Highway** (with AR turn-by-turn lane chevrons) |
| **Camera Buttons** | `Overview`, `Chase`, `Low`, `Hood`, `Top` • Drag to orbit 360° • Scroll to zoom • Double-click to reset |
| **Mission Pills (`M1`–`M13`)** | Bottom strip — click any pill to jump straight to that mission second |
| **Top Mission + OBD-II Bar** | Always-visible active mission badge + live `0x0D` Speed, `0x05` Coolant, `0x5B` SoC, and pulsing DTCs (`P0A7E`, `C0750`) |
| **Live Viva Injector** | Click `Obstacle`, `Pedestrian`, `V2V Brake`, `Cyber Flood`, `Rain Storm`, `Dense Fog`, `Overheat`, `Flat Tire`, `Downhill -11%`, or `Clear All` |
| **Traceback Log** | Opens clickable event history synced to the timeline |
| **SFX Button** | Toggles synthesized Web Audio EV motor & alert sounds |

---

## Key Features
- **Two-Process SIL Architecture (`main.c`)**: `fork()` sensor/attacker child communicates with the parent ECU over a `pipe()` (CAN frames) and UDP `127.0.0.1:5555` (V2V), synchronized every tick via an explicit `0x7FF` (`CAN_ID_TICK_END`) barrier + `poll()`.
- **Cooperative Scheduler & Signal Safety**: 1 s control loop, 5 s navigation, post-nav telemetry snapshot sync, 5 s dashboard/OBD-II display, and `SIGINT`/`SIGTERM` cleanup.
- **Safety-Priority State Machine & PID (`control.c`)**: `CRUISE`, `SLOW`, `BRAKE`, `STOPPED` with strict priority (`Battery Fault > Obstacle/Pedestrian TTC < 2.0 s > V2V > Low SoC < 20% > Drowsy/TPMS/Weather > Driver Request`), PID anti-windup, Coulomb counting (`50 Ah`, `100 A`), regenerative braking (`+0.02%/km/h`), and inverse-variance LiDAR/Camera fusion with a 3-sigma disagreement gate.
- **CAN & V2V Cybersecurity (`can_bus.c`)**: Function-pointer dispatch table (`CAN_DISPATCH[]`), XOR checksum, unknown ID (`0x666`), bad length, CAN flood quarantine (`>5/tick`), rolling-counter replay defense, plausibility range checks, steer-by-wire spoof defense (`0x1D0`), ISO 14229 diagnostic spoof guard, and V2V UDP flood rate limiting (`>3/tick`).
- **A\* Navigation (`nav.c`)**: 8×8 grid A\* pathfinding with Manhattan heuristic, dynamic road-closure replanning (`0x160`), and 5 s GPS logging to `gps.csv` matched exactly to `telemetry_data.js`.
- **Thermal & OBD-II Diagnostics (`diag.c`)**: Coolant fan hysteresis (`90 °C / 80 °C`), linked-list DTC memory (`P0A7E` at `>60 °C`, `C0750` on TPMS `<28 PSI`), and OBD-II PIDs (`0x0D`, `0x05`, `0x5B`, `0x01`).
- **Extended Missions 8–13 (`scenario.csv`, `scenarios/*.csv`)**: Monsoon rain/fog (`0x180`), 3-sigma sensor disagreement, uphill climb / downhill regen (`0x1A0`), TPMS leak (`0x190`), pedestrian crossing AEB (`0x1C0`), steer-by-wire spoof (`0x1D0`), and driver drowsiness (`0x1B0`).

---

## Scenario Presets

| Preset File | Description |
| :--- | :--- |
| `scenario.csv` | **Extended 140s Drive** — All 7 PESU core missions (0–65 s) + Missions 8–13 (72–136 s), arrives at `(7,7)` |
| `scenarios/classic_70s.csv` | Original 0–70 s PES University Challenge grading scenario |
| `scenarios/cyber_warfare.csv` | Heavy CAN flood, bad checksum, replay, range/steer/diag spoof & V2V flood stress test |
| `scenarios/monsoon_night.csv` | Rain & fog, 3-sigma sensor disagreement, TPMS flat tire (`C0750`), pedestrian AEB & drowsiness |
| `scenarios/low_battery_limp.csv` | Starts at 21% SoC, crosses `<20%` speed cap, climbs `+10%` hill & regenerates on `-12.5%` descent |

---

## Troubleshooting

| Issue | Fix |
| :--- | :--- |
| `bad interpreter: /usr/bin/env bash\r` | Run `sed -i 's/\r$//' run.sh test_suite.sh` |
| `Permission denied` on `./run.sh` | Run `chmod +x run.sh test_suite.sh` |
| `smartev` won't compile in Windows CMD/MinGW | `main.c` uses Linux POSIX headers — compile and run inside **Ubuntu / WSL** |
| `dashboard.html` shows old data after `./run.sh` | Press **F5 / Refresh** in your browser |
| Port `5555` already in use | Kill any leftover instance with `pkill -f smartev` |

---

## Project Structure

| File | Description |
| :--- | :--- |
| `ev.h` | Shared constants, CAN IDs (`0x100`–`0x7FF`), `WARN_*` bit flags (21 flags), structs, prototypes |
| `main.c` | `fork()`, `pipe()`, UDP V2V receiver, `0x7FF` tick barrier, cooperative scheduler |
| `can_bus.c` | XOR checksum, `CAN_DISPATCH[]` table, flood/replay/range/steer/diag IDS |
| `control.c` | Priority FSM, PID + anti-windup, sensor fusion, 3-sigma gate, SoC/grade/regen |
| `nav.c` | 8×8 A\* pathfinder, dynamic replanning (`0x160`), `gps.csv` logger |
| `diag.c` | Fan hysteresis, `DtcNode` linked list (`P0A7E`, `C0750`), OBD-II PIDs (`0x0D/0x05/0x5B/0x01`) |
| `ui_and_bb.c` | `scenario.csv` parser, ANSI + OBD-II cockpit, `blackbox.csv`, `telemetry_data.js` |
| `scenario.csv` | Extended 140s scenario (Missions 1–13) |
| `scenarios/*.csv` | Selectable preset scenarios (`classic_70s`, `cyber_warfare`, `monsoon_night`, `low_battery_limp`) |
| `engine3d.js` | Zero-dependency WebGL 3D hyper-coupe & 3D A\* city rendering engine |
| `dashboard.html` | Interactive 3D cockpit, active Mission + live OBD-II bar, mission pills, Live Viva Injector |
| `telemetry_data.js` / `scenarios_data.js` | Generated telemetry datasets loaded offline by `dashboard.html` |
| `Makefile` | Strict C11 build rules (`all`, `run`, `test`, `clean`) |
| `run.sh` / `test_suite.sh` | Log-archiving runner & automated verification suite |
| `REPORT.md` | Requirement → Function → Test Result traceability report |
