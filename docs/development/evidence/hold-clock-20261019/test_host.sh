#!/usr/bin/env bash
set -euo pipefail
cd /amr/firmware
out=build/hold_clock_20261019
ulimit -c 0
gcc -std=c11 -Wall -Wextra -Werror -Iinterfaces "$out/powered-before.c" tests/unit/test_lift_powered_hold.c -o "$out/hold-before"
if "$out/hold-before" > "$out/hold-before.log" 2>&1; then
  echo 'Old implementation unexpectedly passed long-hold regression' >&2; exit 1
fi
grep -F 'state.inputs_valid && state.observed' "$out/hold-before.log"
cmake -S . -B /tmp/amr_hold_clock_make_20261019 -G 'Unix Makefiles' -DAMR_TARGET=host > "$out/host-configure.log" 2>&1
cmake --build /tmp/amr_hold_clock_make_20261019 -j 2 --target amr_lift_runtime_tests amr_lift_powered_hold_tests amr_rotate_runtime_tests amr_mechanism_action_tests amr_rotate_action_tests amr_lift_action_link_tests amr_rotate_action_link_tests > "$out/host-build.log" 2>&1
ctest --test-dir /tmp/amr_hold_clock_make_20261019 -R '^(lift_runtime|lift_powered_hold|rotate_runtime|mechanism_action|rotate_action|lift_action_link|rotate_action_link)$' --output-on-failure | tee "$out/host-tests.log"
