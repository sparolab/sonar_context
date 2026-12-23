#!/usr/bin/env bash
# Default command of Dockerfile.demo: unit tests, then the HoloOcean check.
set -euo pipefail
cd "$(dirname "$0")/.."
data="${SONAR_DATA:-/data}"
if [ ! -d "$data/image" ]; then
  data="$(mktemp -d)"
  echo "[demo] downloading the authors' HoloOcean sample"
  python3 docker/fetch_holoocean.py "$data"
fi
cpp/build/test_sonar_context
python3 -m pytest -q -p no:cacheprovider python/tests
python3 docker/demo_holoocean.py --data "$data" --v1 /opt/v1
