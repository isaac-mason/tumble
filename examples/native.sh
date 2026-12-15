#!/usr/bin/env bash
set -euo pipefail

root="$(cd "$(dirname "$0")/.." && pwd)"
cd "$root"

if [ ! -f build/examples/native/build.ninja ]; then
    cmake --preset examples
fi
cmake --build --preset examples

exec build/examples/native/examples/tumble_examples "$@"
