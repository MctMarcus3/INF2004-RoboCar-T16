#!/usr/bin/env bash
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
LAN_IP="$(ip -4 route get 1.1.1.1 2>/dev/null | awk '{for(i=1;i<=NF;i++) if ($i=="src") print $(i+1)}' | head -n1)"
LAN_IP="${LAN_IP:-0.0.0.0}"

if ! pgrep -x mosquitto >/dev/null 2>&1; then
    echo "Starting Mosquitto MQTT broker on ${LAN_IP}:1883..."
    TMP_CONF="$(mktemp /tmp/robocar_mosquitto.XXXXXX.conf)"
    cat > "$TMP_CONF" <<EOF
listener 1883 0.0.0.0
allow_anonymous true
EOF
    mosquitto -c "$TMP_CONF" -d
    echo "Broker reachable by Pico W at: ${LAN_IP}:1883"
fi

cd "$REPO_ROOT/telemetry_gui"
if [ -f "requirements.txt" ]; then
    exec uv run --with-requirements requirements.txt dashboard.py "$@"
else
    exec uv run --with paho-mqtt --with pyserial dashboard.py "$@"
fi