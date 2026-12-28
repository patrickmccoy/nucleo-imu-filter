#!/usr/bin/env bash
# Line coverage of the firmware code the host tests reach (src/, not the tests or fakes).
# Fails below MIN_LINES percent. Needs Clang and llvm-profdata/llvm-cov (LLVM_PROFDATA, LLVM_COV,
# or xcrun on macOS).
set -euo pipefail
MIN_LINES=${MIN_LINES:-95}
CXX=${CXX:-clang++}
if [[ -z "${LLVM_PROFDATA:-}" ]]; then
    if command -v xcrun > /dev/null; then
        LLVM_PROFDATA="xcrun llvm-profdata"
        LLVM_COV="xcrun llvm-cov"
        CXX=$(xcrun -f clang++)
    else
        LLVM_PROFDATA=llvm-profdata
        LLVM_COV=llvm-cov
    fi
fi
B=build/tests-cov
cmake -S tests/host -B $B -DCMAKE_CXX_COMPILER="$CXX" -DHOST_TESTS_COVERAGE=ON > /dev/null
cmake --build $B -j 4
LLVM_PROFILE_FILE=$B/tests.profraw $B/host_tests
$LLVM_PROFDATA merge -o $B/tests.profdata $B/tests.profraw
$LLVM_COV report $B/host_tests -instr-profile=$B/tests.profdata "$PWD/src" | tee $B/report.txt
$LLVM_COV show $B/host_tests -instr-profile=$B/tests.profdata -format=html -output-dir=$B/html "$PWD/src" > /dev/null
lines=$(awk '/^TOTAL/ {gsub("%", "", $10); print $10}' $B/report.txt)
echo "line coverage ${lines}% (minimum ${MIN_LINES}%)"
awk -v l="$lines" -v m="$MIN_LINES" 'BEGIN { exit !(l >= m) }'
