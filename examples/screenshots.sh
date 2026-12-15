#!/usr/bin/env bash
# screenshots.sh [id filter...]: renders each example offscreen to examples/screenshots/<id>.png, the pictures the README
# links to the examples on the web. no window opens. macOS only
set -euo pipefail

root="$(cd "$(dirname "$0")/.." && pwd)"
cd "$root"

if [ ! -f build/examples/native/build.ninja ]; then
    cmake --preset examples
fi
cmake --build --preset examples --target tumble_examples_screenshots

exec build/examples/native/examples/tumble_examples_screenshots "$@"
