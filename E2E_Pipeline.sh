#!/usr/bin/env bash
set -euo pipefail

# SmartEV All-in-One Automated Demo Script
# Usage:
#   ./E2E_Pipeline.sh                                   # Extended 140s drive (80% SoC) + opens 3D cockpit
#   ./E2E_Pipeline.sh 21                                # Low-battery (<20%) proof + opens 3D cockpit
#   ./E2E_Pipeline.sh 80 classic                        # Classic 70s PESU challenge
#   ./E2E_Pipeline.sh 80 cyber --live                   # Cyber Warfare preset with live ANSI cockpit
#   ./E2E_Pipeline.sh 80 monsoon                        # Monsoon Night preset
#   ./E2E_Pipeline.sh 21 limp                           # Low Battery Limp-Home preset
#   ./E2E_Pipeline.sh 80 --scenario=scenarios/cyber_warfare.csv

ROOT_DIR="$(cd "$(dirname "$0")" && pwd)"
cd "$ROOT_DIR"

SOC="80"
PRESET="extended"
SCENARIO_PATH=""
LIVE_FLAG=""
RUN_TESTS=1

for arg in "$@"; do
    case "$arg" in
        --live)
            LIVE_FLAG="--live"
            ;;
        --skip-tests)
            RUN_TESTS=0
            ;;
        --scenario=*)
            SCENARIO_PATH="${arg#--scenario=}"
            PRESET="custom"
            ;;
        classic|cyber|monsoon|limp|extended)
            PRESET="$arg"
            ;;
        *)
            if [[ "$arg" =~ ^[0-9]+(\.[0-9]+)?$ ]]; then
                SOC="$arg"
            else
                echo "[E2E_Pipeline.sh] Unknown argument: $arg"
                echo "Usage: ./E2E_Pipeline.sh [SOC] [extended|classic|cyber|monsoon|limp] [--live] [--skip-tests]"
                exit 1
            fi
            ;;
    esac
done

if [ -z "$SCENARIO_PATH" ]; then
    case "$PRESET" in
        extended) SCENARIO_PATH="scenario.csv" ;;
        classic)  SCENARIO_PATH="scenarios/classic_70s.csv" ;;
        cyber)    SCENARIO_PATH="scenarios/cyber_warfare.csv" ;;
        monsoon)  SCENARIO_PATH="scenarios/monsoon_night.csv" ;;
        limp)     SCENARIO_PATH="scenarios/low_battery_limp.csv" ;;
    esac
fi

echo "=================================================================="
echo "  SmartEV All-in-One Build, Test, Run & 3D Website Launcher"
echo "=================================================================="

# 1. Ensure LF endings and executable bits
for s in run.sh test_suite.sh E2E_Pipeline.sh; do
    if [ -f "$s" ]; then
        sed -i 's/\r$//' "$s" 2>/dev/null || true
        chmod +x "$s"
    fi
done

# 2. Check compiler
if ! command -v gcc >/dev/null 2>&1; then
    echo "[ERROR] gcc is not installed. Run: sudo apt update && sudo apt install -y gcc make"
    exit 1
fi

# 3. Clean build with strict C11 warnings
echo ""
echo "[1/5] Compiling SmartEV ECU with strict C11 warnings..."
if command -v make >/dev/null 2>&1; then
    make clean >/dev/null
    make all
else
    rm -f *.o smartev
    gcc -std=c11 -Wall -Wextra -Werror -pedantic -O2 \
        main.c can_bus.c control.c nav.c diag.c ui_and_bb.c \
        -lm -o smartev
fi
echo "[OK] Binary built cleanly: ./smartev"

# 4. Run automated verification suite (optional, enabled by default)
if [ "$RUN_TESTS" -eq 1 ] && [ -f test_suite.sh ]; then
    echo ""
    echo "[2/5] Running automated test suite..."
    ./test_suite.sh
    rm -f low_batt.log classic.log
else
    echo ""
    echo "[2/5] Skipping test suite (--skip-tests)"
fi

# 5. Regenerate ALL 5 preset datasets directly from the real C binary (if python3 is available)
echo ""
echo "[3/5] Generating real C-binary telemetry for all 5 3D Cockpit presets..."
if command -v python3 >/dev/null 2>&1; then
    mkdir -p logs .tmp_presets
    ./smartev 80 --scenario=scenario.csv >/dev/null
    cp telemetry_data.js .tmp_presets/extended.js
    ./smartev 80 --scenario=scenarios/classic_70s.csv >/dev/null
    cp telemetry_data.js .tmp_presets/classic.js
    ./smartev 80 --scenario=scenarios/cyber_warfare.csv >/dev/null
    cp telemetry_data.js .tmp_presets/cyber.js
    ./smartev 80 --scenario=scenarios/monsoon_night.csv >/dev/null
    cp telemetry_data.js .tmp_presets/monsoon.js
    ./smartev 21 --scenario=scenarios/low_battery_limp.csv >/dev/null
    cp telemetry_data.js .tmp_presets/limp.js

    python3 - <<'PY'
import json, re, os

meta = [
    ("extended", "Extended 140s (Missions 1–13)", "All 7 PESU missions + rain, sensor mismatch, hill climb/regen, TPMS leak, pedestrian & drowsiness."),
    ("classic",  "Classic 70s Challenge", "Original PES University 0–70s grading scenario."),
    ("cyber",    "Cyber Warfare IDS", "Non-stop CAN flood, bad checksum, replay, range spoof, diag spoof, steer spoof & V2V flood."),
    ("monsoon",  "Monsoon Night", "Heavy rain & fog, 3-sigma sensor disagreement, flat tire (C0750), pedestrian AEB & drowsiness."),
    ("limp",     "Low Battery Limp (21%)", "Starts at 21% SoC, crosses <20% speed cap, climbs +10% grade & recovers energy on -12.5% descent."),
]

def parse_js(path):
    raw = open(path, encoding="utf-8").read()
    body = re.sub(r'^window\.SMARTEV_DATA\s*=\s*', '', raw.strip()).rstrip(';')
    # Quote bare JS object keys for JSON parsing
    body = re.sub(r'([,{]\s*)([a-zA-Z0-9_]+)\s*:', r'\1"\2":', body)
    return json.loads(body)

out = {}
for key, label, desc in meta:
    out[key] = {"label": label, "desc": desc, "data": parse_js(f".tmp_presets/{key}.js")}

with open("scenarios_data.js", "w", encoding="utf-8") as f:
    f.write("window.SMARTEV_PRESETS = " + json.dumps(out, separators=(",", ":")) + ";\n")
print("[OK] scenarios_data.js updated from real C simulation outputs")
PY
    rm -rf .tmp_presets
else
    echo "[SKIP] python3 not found — keeping existing scenarios_data.js"
fi

# 6. Run the requested final scenario so output.log, gps.csv, blackbox.csv, telemetry_data.js match it!
echo ""
echo "[4/5] Running final simulation (SoC=${SOC}%, Scenario=${SCENARIO_PATH})..."
if [ -n "$LIVE_FLAG" ]; then
    ./run.sh "$SOC" "$LIVE_FLAG" "--scenario=${SCENARIO_PATH}"
else
    ./run.sh "$SOC" "--scenario=${SCENARIO_PATH}"
fi

# 7. Open the 3D WebGL Cockpit Website automatically
echo ""
echo "[5/5] Launching 3D WebGL Cockpit (dashboard.html)..."
if grep -qi microsoft /proc/version 2>/dev/null; then
    explorer.exe dashboard.html >/dev/null 2>&1 || true
    echo "[OK] Opened dashboard.html via Windows browser (WSL)."
elif command -v xdg-open >/dev/null 2>&1 && [ -n "${DISPLAY:-}" ]; then
    xdg-open dashboard.html >/dev/null 2>&1 &
    echo "[OK] Opened dashboard.html with xdg-open."
elif command -v open >/dev/null 2>&1; then
    open dashboard.html >/dev/null 2>&1 || true
    echo "[OK] Opened dashboard.html with macOS open."
else
    echo "[INFO] No GUI browser detected. Open this file in your browser:"
    echo "       file://$ROOT_DIR/dashboard.html"
fi

echo ""
echo "=================================================================="
echo "  ALL DONE! Artifacts ready:"
echo "    - Binary      : ./smartev"
echo "    - Logs        : output.log, gps.csv, blackbox.csv (old in logs/)"
echo "    - 3D Website  : dashboard.html (refresh with F5 after any rerun)"
echo "=================================================================="
