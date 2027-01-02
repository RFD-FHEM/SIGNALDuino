#!/bin/sh
# Builds firmware + simulator in a container and runs the Somfy cases.
# Usage: tests/sim_somfy/run.sh [path-to-repo]   (default: this checkout)
set -eu
here=$(cd "$(dirname "$0")" && pwd)
repo=$(cd "${1:-$here/../..}" && pwd)
version=$(git -C "$repo" describe --tags --first-parent --abbrev=1)
docker build -q -t signalduino-sim "$here" >/dev/null
docker run --rm -v "$repo:/repo:ro" -v "$here:/sim:ro" -v signalduino-sim-cache:/cache \
  -e VERSION="$version" signalduino-sim sh -euc '
    mkdir /tmp/fw && cd /tmp/fw
    cp -r /repo/src /repo/platformio.ini /repo/extra_script.py .
    git init -q . && git -c user.name=sim -c user.email=sim@localhost commit -q --allow-empty -m sim && git tag "$VERSION"
    pio run -e nanoCC1101 > /tmp/pio.log 2>&1 || { cat /tmp/pio.log; exit 2; }
    gcc -O2 -Wall -o /tmp/sim /sim/sim.c $(pkg-config --cflags --libs simavr) -lsimavr -lelf
    PYTHONDONTWRITEBYTECODE=1 python3 /sim/run.py /tmp/sim .pio/build/nanoCC1101/*.elf
'
