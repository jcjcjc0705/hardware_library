#!/bin/bash
# The Arduino Mega's sketch (mega_hub), built and uploaded in a container (Dockerfile): the host needs
# docker only.
#   firmware.sh build           the image if it isn't there, then the sketch: build/mega_hub.ino.hex
#   firmware.sh upload [port]   upload it over the Mega's own USB (default: the only Arduino Mega plugged in)
set -euo pipefail
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
IMAGE=mega_hub:local
FQBN=arduino:avr:mega:cpu=atmega2560
SKETCH=mega_hub

image() {
    docker image inspect "$IMAGE" &> /dev/null || docker build -t "$IMAGE" "$DIR"
}

case "${1:-}" in
    build)
        image
        docker run --rm -u "$(id -u):$(id -g)" -v "$DIR:/fw" "$IMAGE" \
            arduino-cli compile --fqbn "$FQBN" --output-dir build "$SKETCH"
        ;;
    upload)
        image
        port="${2:-}"
        if [[ -z "$port" ]]; then
            # the Mega's USB chip: Arduino's 2341:0042 / 2341:0010, or a clone's CH340 (1a86:7523)
            port="$(ls /dev/serial/by-id/ 2>/dev/null | grep -iE 'arduino.*mega|Arduino_Mega|1a86|wch|CH340' | head -1 || true)"
            [[ -n "$port" ]] && port="/dev/serial/by-id/$port"
        fi
        [[ -n "$port" && -e "$port" ]] || { echo "no Arduino Mega found: give its port (/dev/ttyACM*, /dev/ttyUSB*)" >&2; exit 1; }
        [[ -f "$DIR/build/$SKETCH.ino.hex" ]] || { echo "no build: firmware.sh build first" >&2; exit 1; }
        real="$(readlink -f "$port")"
        docker run --rm --device "$real:$real" -v "$DIR:/fw" "$IMAGE" \
            arduino-cli upload --fqbn "$FQBN" --port "$real" --input-dir build "$SKETCH"
        ;;
    *)
        sed -n '2,6p' "$0" | sed 's/^# \{0,1\}//'
        exit 1
        ;;
esac
