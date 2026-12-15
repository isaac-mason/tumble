#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.."
: "${EMSDK:?Source emsdk_env.sh first}"
cmake --preset demo-web
cmake --build --preset demo-web --target destruction
exec python3 demos/destruction/serve.py
