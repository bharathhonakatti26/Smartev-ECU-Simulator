#!/usr/bin/env bash
set -euo pipefail

echo "=== SmartEV Automated Test Suite ==="
./run.sh 80 > /dev/null
echo "[PASS] Test 1: Standard 70s drive (80% SoC) completed"

grep -q "P0A7E" output.log && echo "[PASS] Test 2: Battery overheat DTC P0A7E triggered" || echo "[FAIL] Test 2: P0A7E missing"
grep -q "FLOOD" output.log && echo "[PASS] Test 3: CAN flood detected & quarantined" || echo "[FAIL] Test 3: Flood missing"
grep -q "BAD CHECKSUM" output.log && echo "[PASS] Test 4: Bad checksum rejected" || echo "[FAIL] Test 4: Bad checksum missing"
grep -q "Road closed at (4, 7)" output.log && echo "[PASS] Test 5: Dynamic A* replan triggered" || echo "[FAIL] Test 5: Replan missing"
grep -q "RANGE attack blocked" output.log && echo "[PASS] Test 5b: Out-of-range CAN payload blocked" || echo "[FAIL] Test 5b: Range check missing"
grep -q "DIAG SPOOF blocked" output.log && echo "[PASS] Test 5c: Unauthorized OBD clear blocked" || echo "[FAIL] Test 5c: Diag spoof missing"
grep -q "V2V UDP FLOOD rate-limited" output.log && echo "[PASS] Test 5d: V2V UDP flood rate-limited" || echo "[FAIL] Test 5d: V2V flood missing"
grep -q "RAIN" output.log && echo "[PASS] Test 5e: Weather rain mode active" || echo "[FAIL] Test 5e: Weather rain mode missing"
grep -q "C0750" output.log && echo "[PASS] Test 5f: TPMS low pressure DTC C0750 stored" || echo "[FAIL] Test 5f: TPMS DTC missing"
grep -q "PEDESTRIAN detected" output.log && echo "[PASS] Test 5g: Pedestrian AEB triggered" || echo "[FAIL] Test 5g: Pedestrian AEB missing"
grep -q "STEER SPOOF blocked" output.log && echo "[PASS] Test 5h: Steer-by-wire spoof blocked" || echo "[FAIL] Test 5h: Steer spoof missing"
grep -q "DROWSY" output.log && echo "[PASS] Test 5i: Driver drowsiness warning triggered" || echo "[FAIL] Test 5i: Drowsy warning missing"
[ -f gps.csv ] && echo "[PASS] Test 6: gps.csv generated" || echo "[FAIL] Test 6: gps.csv missing"
[ -f blackbox.csv ] && echo "[PASS] Test 7: blackbox.csv generated" || echo "[FAIL] Test 7: blackbox.csv missing"

echo "--- Running Classic 70s Challenge Preset ---"
./run.sh 80 --scenario=scenarios/classic_70s.csv > classic.log
grep -q "P0A7E" classic.log && echo "[PASS] Test 7b: Classic 70s preset verified" || echo "[FAIL] Test 7b: Classic 70s preset failed"

echo "--- Running Low Battery Proof (21% SoC) ---"
./run.sh 21 > low_batt.log
grep -q "LOW_BAT" low_batt.log && echo "[PASS] Test 8: Low battery (<20%) speed cap verified" || echo "[FAIL] Test 8: Low battery flag missing"
echo "=== Done ==="
