#!/bin/bash
# Alle Tests am PC ausfuehren (ohne ESP32):
#   1. Regelungskern gegen ROV-Modellvarianten   (sim_holds.cpp)
#   2. Firmware Stage 5 und Stage 6 gegen simulierte Hardware (fw_test.cpp),
#      inkl. Vergleich: Stage 6 steuert die Thruster exakt wie Stage 5 an.
#   3. Rohdatenstrom von Stage 6 mit dem Kursskript joystick_pi(+sensor_viz).py dekodieren.
set -e
cd "$(dirname "$0")"
OUT="${TMPDIR:-/tmp}/rov_host_tests"; mkdir -p "$OUT"
LIB="$(ls -d "$HOME"/.pio-build/ROV_ESP32/libdeps/esp32dev/*MS5837* | head -1)"
CXX="clang++ -std=c++17 -O1 -w -Istub -I../include"

echo "== 1. Regelungskern"
$CXX -O2 sim_holds.cpp -o "$OUT/sim_holds" && "$OUT/sim_holds" | tail -8

echo; echo "== 2a. Firmware Stage 5 (Vergleichswerte)"
$CXX -I"$LIB" -DSTAGE=5 -DFIRMWARE='"../5_RemoteControlSensors.cpp"' -DRAWFILE='"/dev/null"' \
  fw_test.cpp "$LIB/MS5837.cpp" -o "$OUT/fw5" && "$OUT/fw5" > "$OUT/fw5.txt"; grep -E "PASS|FAIL|TEST|ALLE" "$OUT/fw5.txt"

echo; echo "== 2b. Firmware Stage 6"
$CXX -DSTAGE=6 -DFIRMWARE='"../6_Autonomy.cpp"' -DRAWFILE="\"$OUT/raw_stream.txt\"" \
  fw_test.cpp -o "$OUT/fw6" && "$OUT/fw6" > "$OUT/fw6.txt" || true; grep -v "^CMP" "$OUT/fw6.txt"

echo; echo "== 2c. Stage 6 gegen Stage 5: Richtungen, GAIN/TGAIN, Mischer, Druck"
if diff <(grep "^CMP" "$OUT/fw5.txt") <(grep "^CMP" "$OUT/fw6.txt"); then
  echo "PASS  identisch ($(grep -c '^CMP MIX' "$OUT/fw6.txt") Fahrbefehle, PWM-Ticks aller 6 Thruster gleich)"
else
  echo "FAIL  Unterschiede zwischen Stage 5 und Stage 6"; exit 1
fi
grep -q "ALLE TESTS BESTANDEN" "$OUT/fw6.txt" || exit 1
