#!/bin/sh
set -e
cd "$(dirname "$0")/.."

(cd js && pnpm install --frozen-lockfile && pnpm run build:wasm && pnpm run build)
(cd js/examples && npm ci --no-audit --no-fund && npm run typecheck && npm run build)
(cd website && npm ci --no-audit --no-fund && npm run build)
cmake --preset examples-web
cmake --build --preset examples-web

cmake --preset demo-web
cmake --build --preset demo-web

rm -rf site
mkdir -p site/js/examples site/examples
cp -r website/dist/. site/
cp -r js/examples/dist/. site/js/examples/
examples=build/examples/web/examples
cp "$examples/tumble_examples.js" "$examples/tumble_examples.wasm" "$examples/tumble_examples.data" site/examples/
cp "$examples/tumble_examples.html" site/examples/index.html
for demo in grocery destruction wizard racing; do
    mkdir -p "site/demos/$demo"
    cp -r "build/demo/web/demos/$demo/dist/." "site/demos/$demo/"
done
echo "built: ./site"
