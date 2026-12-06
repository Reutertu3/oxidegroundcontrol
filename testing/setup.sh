#!/usr/bin/env bash
# Installs the tools of the live checks in .tools/venv (git does not track .tools/). Refer to testing/README.md.
set -euo pipefail
cd "$(dirname "$0")/.."
python3 -m venv .tools/venv
.tools/venv/bin/pip install -q --disable-pip-version-check pymavlink pyserial
for tool in xdotool ffmpeg; do
    command -v "$tool" >/dev/null || echo "missing: $tool (screenshot.sh needs it)"
done
.tools/venv/bin/python -c "import pymavlink, serial; print('pymavlink and pyserial: ok')"
