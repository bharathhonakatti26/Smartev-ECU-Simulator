#!/usr/bin/env bash
set -euo pipefail

mkdir -p logs
ts="$(date +%Y%m%d_%H%M%S)"

for artifact in output.log gps.csv blackbox.csv; do
    if [ -f "$artifact" ]; then
        base="${artifact%.*}"
        ext="${artifact##*.}"
        cp "$artifact" "logs/${base}_${ts}.${ext}"
        echo "[run.sh] Archived previous $artifact to logs/${base}_${ts}.${ext}"
    fi
done

echo "[run.sh] Compiling with strict warnings (-Wall -Wextra -Werror -pedantic -O2)..."
if command -v make >/dev/null 2>&1; then
    make all
else
    gcc -std=c11 -Wall -Wextra -Werror -pedantic -O2 \
        main.c can_bus.c control.c nav.c diag.c ui_and_bb.c \
        -lm -o smartev
fi

SOC="${1:-80}"
shift || true

echo "[run.sh] Running SmartEV (SoC=${SOC}%, args: $*)..."
./smartev "$SOC" "$@" | tee output.log
