#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "$0")" && pwd)"
OUT="${ROOT}/out/tests"
mkdir -p "${OUT}"

echo "== Building & running LnlI2CSensors host unit tests =="
xcrun clang++ -std=c++17 -O2 -Wall -Wextra \
  -I"${ROOT}/LnlI2CSensors" \
  "${ROOT}/LnlI2CSensors/tests/sensor_parse_test.cpp" \
  -o "${OUT}/sensor_parse_test"
"${OUT}/sensor_parse_test"

echo "== Building & running LnlI2CTouch host unit tests =="
xcrun clang++ -std=c++17 -O2 -Wall -Wextra \
  -I"${ROOT}/LnlI2CTouch" \
  "${ROOT}/LnlI2CTouch/tests/touch_parse_test.cpp" \
  -o "${OUT}/touch_parse_test"
"${OUT}/touch_parse_test"

echo "All host unit tests passed!"
