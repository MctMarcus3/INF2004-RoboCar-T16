#!/usr/bin/env python3
"""
RoboCar Curses Dashboard
Streams telemetry from 'robocar/telemetry' and transmits controls via 'robocar/cmd'.
"""

import curses
from robot_protocol import decode_telemetry, encode_command
import time
import threading
from collections import deque
import paho.mqtt.client as mqtt

# --- Configuration ---
BROKER_HOST = "localhost"
BROKER_PORT = 1883
TOPIC_TELEMETRY = "robocar/telemetry"
TOPIC_CMD = "robocar/cmd"
TOPIC_CONFIG = "robocar/config"

# --- Thread-Safe Global State ---
state_lock = threading.Lock()
telemetry_data = {
    "act": "WAITING...",
    "code": "NONE",
    "l": 0,
    "r": 0,
    "last_seen": None,
    "packets_rx": 0,
}
mqtt_connected = False
action_logs = deque(maxlen=6)


def add_log(msg: str):
    timestamp = time.strftime("%H:%M:%S")
    with state_lock:
        action_logs.append(f"[{timestamp}] {msg}")


# --- MQTT Callbacks ---
def on_connect(client, userdata, flags, rc, properties=None):
    global mqtt_connected
    if rc == 0:
        mqtt_connected = True
        client.subscribe(TOPIC_TELEMETRY)
        add_log("Connected to Mosquitto broker.")
    else:
        mqtt_connected = False
        add_log(f"Broker connection rejected (code {rc})")


def on_disconnect(client, userdata, *args):
    global mqtt_connected
    mqtt_connected = False
    add_log("Disconnected from Mosquitto broker.")


def on_message(client, userdata, msg):
    global telemetry_data
    try:
        payload = decode_telemetry(msg.payload)
        with state_lock:
            fresh = not msg.retain and payload["sequence"] != telemetry_data.get("sequence")
            telemetry_data.update(payload)
            telemetry_data["act"] = payload.get("act", "UNKNOWN")
            telemetry_data["code"] = payload.get("code", "NONE")
            telemetry_data["l"] = int(payload.get("l", 0))
            telemetry_data["r"] = int(payload.get("r", 0))
            if fresh:
                telemetry_data["last_seen"] = time.monotonic()
            if msg.retain:
                telemetry_data["valid"] = 0
            telemetry_data["packets_rx"] += 1
    except Exception as e:
        add_log(f"Binary Parse Error: {e}")


# --- UI Drawing Routine ---
def draw_dashboard(stdscr, client):
    # Setup curses environment
    curses.curs_set(0)
    stdscr.nodelay(True)
    stdscr.timeout(50)  # 20 Hz UI refresh loop

    # Initialize color pairs
    curses.start_color()
    curses.use_default_colors()
    curses.init_pair(1, curses.COLOR_GREEN, -1)   # Connected / Active / OK
    curses.init_pair(2, curses.COLOR_RED, -1)     # Offline / Alert / Stop
    curses.init_pair(3, curses.COLOR_YELLOW, -1)  # Warnings / Barcode
    curses.init_pair(4, curses.COLOR_CYAN, -1)    # Headers / Values
    curses.init_pair(5, curses.COLOR_WHITE, curses.COLOR_BLUE)  # Sensor Active

    while True:
        # Check terminal size
        h, w = stdscr.getmaxyx()
        if h < 24 or w < 72:
            stdscr.clear()
            stdscr.addstr(0, 0, f"Terminal too small ({w}x{h}). Require >= 72x24.")
            stdscr.refresh()
            time.sleep(0.2)
            continue

        stdscr.erase()

        # 1. Header Box
        stdscr.attron(curses.A_BOLD)
        stdscr.addstr(1, 2, "=== ROBOCAR TELEMETRY & COMMAND CONSOLE ===", curses.color_pair(4))
        stdscr.attroff(curses.A_BOLD)

        # Broker Status Indicator
        status_text = "BROKER: ONLINE" if mqtt_connected else "BROKER: DISCONNECTED"
        status_color = curses.color_pair(1) if mqtt_connected else curses.color_pair(2)
        stdscr.addstr(1, w - len(status_text) - 4, status_text, status_color | curses.A_BOLD)
        stdscr.hline(2, 2, "-", w - 4)

        # 2. Extract Data Snapshot
        with state_lock:
            snap = dict(telemetry_data)
            logs = list(action_logs)

        # Link activity age
        now = time.monotonic()
        if snap["last_seen"] is None:
            robot_status = "WAITING FOR PICO..."
            robot_color = curses.color_pair(3)
        elif now - snap["last_seen"] > 3.0:
            robot_status = f"PICO STALLED ({int(now - snap['last_seen'])}s ago)"
            robot_color = curses.color_pair(2)
        else:
            robot_status = "PICO LINK ACTIVE"
            robot_color = curses.color_pair(1)

        stdscr.addstr(3, 4, f"Link Status : ", curses.A_DIM)
        stdscr.addstr(robot_status, robot_color | curses.A_BOLD)
        stdscr.addstr(3, 42, f"RX Packets  : {snap['packets_rx']}", curses.color_pair(4))

        # 3. Telemetry Block
        stdscr.addstr(5, 2, "┌─ ROBOT TELEMETRY ──────────────────────────────────────────────────┐")
        for y in range(6, 12):
            stdscr.addstr(y, 2, "│")
            stdscr.addstr(y, 71, "│")
        stdscr.addstr(12, 2, "└────────────────────────────────────────────────────────────────────┘")

        # Action Display
        act_str = snap["act"]
        act_attr = curses.color_pair(1) | curses.A_BOLD
        if "STOP" in act_str:
            act_attr = curses.color_pair(2) | curses.A_BOLD
        elif "TURN" in act_str:
            act_attr = curses.color_pair(3) | curses.A_BOLD

        stdscr.addstr(6, 4, f"Current Action : ")
        stdscr.addstr(f"{act_str:<18}", act_attr)

        # Barcode
        stdscr.addstr(7, 4, f"Last Barcode   : ")
        stdscr.addstr(f"[{snap['code']}]", curses.color_pair(3) | curses.A_BOLD)

        stdscr.addstr(8, 4, f"Encoder counts: {snap.get('left_count', 0)} / {snap.get('right_count', 0)}  Faults: {snap.get('faults', 0):02x}")

        # IR Sensor Visualizer
        stdscr.addstr(9, 4, "Line Trackers  : ")
        
        # Left sensor box
        if snap["l"] == 1:
            stdscr.addstr("[LEFT: LINE] ", curses.color_pair(1) | curses.A_BOLD)
        else:
            stdscr.addstr("[LEFT: ----] ", curses.color_pair(2))

        # Right sensor box
        if snap["r"] == 1:
            stdscr.addstr("[RIGHT: LINE]", curses.color_pair(1) | curses.A_BOLD)
        else:
            stdscr.addstr("[RIGHT: ----]", curses.color_pair(2))

        # Sensor visual bar
        l_char = "██" if snap["l"] == 1 else "  "
        r_char = "██" if snap["r"] == 1 else "  "
        stdscr.addstr(10, 21, f"|{l_char}|  |{r_char}|", curses.color_pair(4))
        if snap.get("valid") and snap["last_seen"] is not None and now - snap["last_seen"] <= 3.0:
            speed_label = f"Speed cm/s: L={snap['left_speed']:5.1f} R={snap['right_speed']:5.1f}"
        else:
            speed_label = "Speed cm/s: -- (uncalibrated/invalid/stale)"
        stdscr.addstr(11, 4, speed_label)

        # 4. Command Keybinds Reference Block
        stdscr.addstr(14, 2, "┌─ CONTROL PADS ─────────────────────────────────────────────────────┐")
        stdscr.addstr(15, 4, "[W] Drive Fwd   |  [A] Turn Left   |  [D] Turn Right", curses.color_pair(4))
        stdscr.addstr(16, 4, "[S] Estop       |  [Q] Spin U-Turn L  |  [E] Spin U-Turn R", curses.color_pair(4))
        stdscr.addstr(17, 4, "[SPACE] Resume Line Follow       |  [X] Exit Dashboard", curses.A_BOLD)
        stdscr.addstr(18, 2, "└────────────────────────────────────────────────────────────────────┘")

        # 5. Activity Event Log Block
        stdscr.addstr(19, 2, "EVENT LOG:")
        row = 20
        for entry in logs[-max(h - 21, 1):]:
            stdscr.addstr(row, 4, entry[:65], curses.A_DIM)
            row += 1

        stdscr.refresh()

        # 6. Key Input Handling
        try:
            key = stdscr.getch()
        except curses.error:
            key = -1

        if key != -1:
            k = chr(key).lower() if 0 <= key <= 255 else ""

            if k == "w" or key == curses.KEY_UP:
                client.publish(TOPIC_CMD, encode_command("STRAIGHT"))
                add_log("TX -> CMD:STRAIGHT")
            elif k == "s" or key == curses.KEY_DOWN:
                client.publish(TOPIC_CMD, encode_command("STOP"))
                add_log("TX -> CMD:STOP")
            elif k == "a" or key == curses.KEY_LEFT:
                client.publish(TOPIC_CMD, encode_command("LEFT"))
                add_log("TX -> CMD:LEFT")
            elif k == "d" or key == curses.KEY_RIGHT:
                client.publish(TOPIC_CMD, encode_command("RIGHT"))
                add_log("TX -> CMD:RIGHT")
            elif k == "q":
                client.publish(TOPIC_CMD, encode_command("UTURN_L"))
                add_log("TX -> CMD:UTURN_L")
            elif k == "e":
                client.publish(TOPIC_CMD, encode_command("UTURN_R"))
                add_log("TX -> CMD:UTURN_R")
            elif k == " ":
                client.publish(TOPIC_CMD, encode_command("RESUME"))
                add_log("TX -> CMD:RESUME (Auto Line-Follow)")
            elif k == "x" or key == 27:  # ESC or X
                break


def main():
    # Instantiate Paho MQTT with cross-version compatibility (v1 & v2)
    try:
        client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
    except AttributeError:
        client = mqtt.Client()

    client.on_connect = on_connect
    client.on_disconnect = on_disconnect
    client.on_message = on_message

    add_log(f"Connecting to broker {BROKER_HOST}:{BROKER_PORT}...")
    try:
        client.connect(BROKER_HOST, BROKER_PORT, keepalive=60)
        client.loop_start()
    except Exception as e:
        print(f"Failed to connect to Mosquitto at {BROKER_HOST}:{BROKER_PORT} - {e}")
        return

    try:
        curses.wrapper(lambda stdscr: draw_dashboard(stdscr, client))
    finally:
        client.loop_stop()
        client.disconnect()


if __name__ == "__main__":
    main()
