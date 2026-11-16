#!/usr/bin/env bash
# Dong goi thu muc nap vao Pi: pi4/dist/pi4_bundle.tar.gz (phang, khong can cau truc du an)
set -e
cd "$(dirname "$0")"
rm -rf dist/pi4_bundle && mkdir -p dist/pi4_bundle
cp pi_tune.py requirements-pi.txt README_PI.md dist/pi4_bundle/
cp ../src/px4_hybrid_bo_tune.py ../src/freq_id.py dist/pi4_bundle/
(cd dist && tar czf pi4_bundle.tar.gz pi4_bundle)
echo "Da tao: $(pwd)/dist/pi4_bundle.tar.gz"
