#!/usr/bin/env bash
# Builds the firmware that crates/purifier/tests run, the variants of the 3H
# and the images of the Elite, 4, 4 Pro and Smartmi, from a checkout of
# IoT-Liberator/Xiaomi-STM32-Embassy, and writes the variables that name them.
# Usage: build-firmware.sh CHECKOUT ENV_FILE    (then: set -a; . ENV_FILE)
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
for board in meb1 mb5 vb4 za1; do
  name=$(echo "$board" | tr a-z A-Z)
  cargo xtask build --release --locked --board "$board"
  cargo xtask pack --locked --board "$board" --out "$mcu/target/cortexsim-$board.bin"
  elf=$mcu/target/sim-$board/$target/release/app-purifier
  test -f "$elf"
  test -f "$mcu/target/cortexsim-$board.bin"
  printf 'PEMU_%s_ELF="%s"\nPEMU_%s_TRANSFER="%s"\n' "$name" "$elf" "$name" "$mcu/target/cortexsim-$board.bin" >> "$out.new"
done
version=$(sed -n '/^\[workspace.package\]/,/^\[/s/^version = "\(.*\)"$/\1/p' Cargo.toml)
test -n "$version"
printf 'PEMU_PRODUCTS_VERSION="%s"\n' "$version" >> "$out.new"
printf 'PEMU_GOLDEN_UI="%s"\n' "$root/sim/renode/golden/ui" >> "$out.new"
mv "$out.new" "$out"
