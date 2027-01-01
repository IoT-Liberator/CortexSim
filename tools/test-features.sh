#!/bin/sh
# Build and test cortexsim-core in each configuration its features promise,
# besides the default one: each family alone, and no family at all.
# With arguments, only the named ones ("none" for no family).
# A warning fails the run.
set -eu
export CARGO_BUILD_WARNINGS=deny
cd "$(dirname "$0")/.."
[ $# -gt 0 ] || set -- none stm32f1 stm32f4 stm32f0 gd32f30x rtl8762c
for config in "$@"; do
    echo "== features: $config"
    if [ "$config" = none ]; then features=; else features=$config; fi
    cargo test --locked --release --no-fail-fast -p cortexsim-core --no-default-features --features "$features"
done
