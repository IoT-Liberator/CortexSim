#!/usr/bin/env bash
# Builds the 3H firmware variants that crates/purifier/tests run, from a
# checkout of IoT-Liberator/Xiaomi-STM32-Embassy, and writes the variables
# that name them.
# Usage: build-3h-firmware.sh CHECKOUT ENV_FILE    (then: set -a; . ENV_FILE)
set -euo pipefail
root=$(cd "$1" && pwd)
out=$2
mcu=$root/mcu
target=thumbv7em-none-eabihf
cd "$mcu"
build() { # VARIABLE FEATURES (empty: the hardware build)
  local dir=target/cortexsim-$(echo "${2:-hw}" | tr ',' '_')
  local args=(--locked --release -p app-3h --target "$target" --target-dir "$dir")
  [ -z "$2" ] || args+=(--no-default-features --features "$2")
  cargo build "${args[@]}"
  test -f "$dir/$target/release/app-3h"
  printf '%s="%s"\n' "$1" "$mcu/$dir/$target/release/app-3h" >> "$out.new"
}
rm -f "$out.new"
build PEMU_APP3H_ELF ""
build PEMU_APP3H_SIM_ELF sim
build PEMU_APP3H_BRAKE_ELF sim,fan-brake
build PEMU_APP3H_PARAMS_UNKNOWN_ELF sim,sim-params-unknown
build PEMU_APP3H_FAULT_ELF sim,sim-fault-inject
build PEMU_APP3H_BRAKE_FAULT_ELF sim,sim-fault-inject,fan-brake
build PEMU_APP3H_CURVE_ELF sim,sim-curve-forced
printf 'PEMU_GOLDEN_UI="%s"\n' "$root/sim/renode/golden/ui" >> "$out.new"
mv "$out.new" "$out"
