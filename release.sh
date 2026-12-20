#!/usr/bin/env bash
# Publishes a new release to GitHub Pages (the docs/ folder) with the next version number.
# Run ./build.sh first if the Rust code changed. Then: ./release.sh "What changed"
# It bumps VERSION, stamps it into the page (the label and the ?v= tags that make phones fetch
# the new files instead of old cached ones), copies the build into docs/, commits and pushes.
set -euo pipefail
cd "$(dirname "$0")"
OLD=$(cat VERSION)
NEW=$((OLD + 1))
echo "$NEW" > VERSION
sed -i -E "s/\?v=${OLD}\"/?v=${NEW}\"/g; s/>v${OLD}</>v${NEW}</g" web/index.html
grep -q ">v${NEW}<" web/index.html || { echo "version label not found in web/index.html"; exit 1; }
mkdir -p dist docs
cp web/index.html dist/
[ -f web/sample.json ] && cp web/sample.json dist/
[ -f web/terrain.json ] && cp web/terrain.json dist/
cp dist/index.html dist/drive_vibe.js dist/drive_vibe_bg.wasm docs/
[ -f dist/sample.json ] && cp dist/sample.json docs/
[ -f dist/terrain.json ] && cp dist/terrain.json docs/
touch docs/.nojekyll
git add -A
git commit -q -m "Release v${NEW}: ${1:-update}"
git push
echo "Released v${NEW}"
