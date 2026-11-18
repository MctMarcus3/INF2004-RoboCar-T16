#!/usr/bin/env -S uv run --script
# /// script
# requires-python = ">=3.11"
# dependencies = [
#   "paho-mqtt>=2.1.0",
# ]
# ///
"""Assign Code 39 barcode letters to robot actions over MQTT and monitor telemetry."""

import argparse
import queue
import sys
import tkinter as tk
from tkinter import messagebox, ttk
import paho.mqtt.client as mqtt

import robot_protocol as proto

ACTION_LABELS = {
    "STRAIGHT": "Straight (Forward)",
    "TURN_LEFT": "Left (90° CCW)",
    "TURN_RIGHT": "Right (90° CW)",
    "UTURN_LEFT": "U-Turn Left (180° CCW)",
    "UTURN_RIGHT": "U-Turn Right (180° CW)",
    "STOP": "Stop & Disarm",
    "LINE_FOLLOW": "Ignore / Line Follow",
}


def build_mqtt_client(host: str, port: int, telemetry_topic: str, rx_queue: queue.Queue | None = None):
    client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)

    def on_connect(c, userdata, flags, rc, properties=None):
        if rc == 0:
            c.subscribe(telemetry_topic, qos=0)
            if rx_queue:
                rx_queue.put(("status", f"Connected to {host}:{port}"))
        elif rx_queue:
            rx_queue.put(("status", f"Broker rejected connection (rc={rc})"))

    def on_message(c, userdata, msg):
        if not rx_queue:
            return
        try:
            data = proto.decode_telemetry(msg.payload)
            rx_queue.put(("telemetry", data))
        except Exception:
            pass

    client.on_connect = on_connect
    client.on_message = on_message
    client.connect(host, port, keepalive=15)
    client.loop_start()
    return client


def run_gui(host: str, port: int, cmd_topic: str, tel_topic: str) -> None:
    rx_queue: queue.Queue = queue.Queue()
    mappings: dict[str, str] = {
        "A": "TURN_LEFT",
        "B": "TURN_RIGHT",
        "C": "STRAIGHT",
        "D": "UTURN_LEFT",
        "E": "UTURN_RIGHT",
        "S": "STOP",
    }

    root = tk.Tk()
    root.title("CSC16 RoboCar — Barcode Action Mapper (uv)")
    root.geometry("520x430")
    root.resizable(False, False)

    main = ttk.Frame(root, padding=14)
    main.pack(fill="both", expand=True)

    # Broker row
    broker_frame = ttk.LabelFrame(main, text="MQTT Connection", padding=8)
    broker_frame.pack(fill="x", pady=(0, 10))

    host_var = tk.StringVar(value=host)
    port_var = tk.StringVar(value=str(port))
    topic_var = tk.StringVar(value=cmd_topic)
    status_var = tk.StringVar(value="Connecting...")

    ttk.Label(broker_frame, text="Host:").grid(row=0, column=0, sticky="w")
    ttk.Entry(broker_frame, textvariable=host_var, width=16).grid(row=0, column=1, padx=4)
    ttk.Label(broker_frame, text="Port:").grid(row=0, column=2, sticky="w")
    ttk.Entry(broker_frame, textvariable=port_var, width=6).grid(row=0, column=3, padx=4)
    ttk.Label(broker_frame, text="Cmd Topic:").grid(row=0, column=4, sticky="w")
    ttk.Entry(broker_frame, textvariable=topic_var, width=14).grid(row=0, column=5, padx=4)

    client_holder = {"client": None}

    def reconnect():
        if client_holder["client"] is not None:
            client_holder["client"].loop_stop()
            client_holder["client"].disconnect()
        try:
            client_holder["client"] = build_mqtt_client(
                host_var.get().strip(), int(port_var.get().strip()), tel_topic, rx_queue
            )
        except Exception as exc:
            status_var.set(f"Error: {exc}")

    ttk.Button(broker_frame, text="Connect", command=reconnect).grid(row=1, column=0, pady=(6, 0))
    ttk.Label(broker_frame, textvariable=status_var).grid(row=1, column=1, columnspan=5, sticky="w", pady=(6, 0))

    # Assignment row
    assign_frame = ttk.LabelFrame(main, text="Assign Barcode Letter to Action", padding=8)
    assign_frame.pack(fill="x", pady=(0, 10))

    letter_var = tk.StringVar(value="A")
    action_var = tk.StringVar(value="STRAIGHT")

    ttk.Label(assign_frame, text="Barcode Letter:").grid(row=0, column=0, sticky="w")
    letter_box = ttk.Combobox(
        assign_frame, textvariable=letter_var, values=list(proto.SYMBOLS), width=5, state="readonly"
    )
    letter_box.grid(row=0, column=1, padx=6)

    ttk.Label(assign_frame, text="Robot Action:").grid(row=0, column=2, sticky="w")
    action_box = ttk.Combobox(
        assign_frame, textvariable=action_var, values=list(ACTION_LABELS.keys()), width=16, state="readonly"
    )
    action_box.grid(row=0, column=3, padx=6)

    table = ttk.Treeview(main, columns=("letter", "action", "desc"), show="headings", height=7)
    table.heading("letter", text="Barcode")
    table.heading("action", text="Action Code")
    table.heading("desc", text="Behaviour")
    table.column("letter", width=70, anchor="center")
    table.column("action", width=130, anchor="center")
    table.column("desc", width=270, anchor="w")
    table.pack(fill="both", expand=True, pady=(0, 10))

    def refresh_table():
        for row in table.get_children():
            table.delete(row)
        for code, act in sorted(mappings.items()):
            table.insert("", "end", values=(f"*{code}*", act, ACTION_LABELS.get(act, act)))

    def send_assignment():
        code = letter_var.get()
        act = action_var.get()
        c = client_holder["client"]
        if c is None:
            messagebox.showerror("Not Connected", "Connect to the MQTT broker first.")
            return
        try:
            payload = proto.encode_mapping(code, act)
            c.publish(topic_var.get().strip(), payload=payload, qos=0)
            mappings[code] = act
            refresh_table()
            status_var.set(f"Sent *{code}* -> {act} (0x{payload.hex()})")
        except Exception as exc:
            messagebox.showerror("Publish Failed", str(exc))

    ttk.Button(assign_frame, text="Assign via MQTT", command=send_assignment).grid(row=0, column=4, padx=6)

    # Live telemetry readout
    live_var = tk.StringVar(value="Last Barcode: NONE | Nav State: — | Action: —")
    ttk.Label(main, textvariable=live_var, font=("TkDefaultFont", 10, "bold")).pack(anchor="w")

    def poll_rx():
        while True:
            try:
                kind, item = rx_queue.get_nowait()
            except queue.Empty:
                break
            if kind == "status":
                status_var.set(item)
            elif kind == "telemetry":
                live_var.set(
                    f"Last Barcode: *{item.get('code', 'NONE')}*  |  "
                    f"Nav: {item.get('state', '—')}  |  Action: {item.get('act', '—')}"
                )
        root.after(100, poll_rx)

    refresh_table()
    reconnect()
    root.after(100, poll_rx)
    root.mainloop()

def send_power_cmd(cmd_name: str):
    c = client_holder["client"]
    if c is None:
        messagebox.showerror("Not Connected", "Connect to the MQTT broker first.")
        return
    payload = proto.encode_command(cmd_name)
    c.publish(topic_var.get().strip(), payload=payload, qos=0)
    status_var.set(f"Sent {cmd_name} (0x{payload.hex()})")

ctrl_frame = ttk.LabelFrame(main, text="Robot Mission Control", padding=8)
ctrl_frame.pack(fill="x", pady=(0, 10))
ttk.Button(ctrl_frame, text="ARM / START (Follow Line)", command=lambda: send_power_cmd("ARM_START")).pack(side="left", padx=4)
ttk.Button(ctrl_frame, text="STOP / STANDBY", command=lambda: send_power_cmd("DISARM_STOP")).pack(side="left", padx=4)

def main() -> None:
    parser = argparse.ArgumentParser(description="Map Code 39 barcode characters to RoboCar actions over MQTT.")
    parser.add_argument("--host", default="127.0.0.1", help="MQTT broker IP/hostname")
    parser.add_argument("--port", type=int, default=1883, help="MQTT broker port")
    parser.add_argument("--cmd-topic", default="robot/command", help="MQTT command topic")
    parser.add_argument("--tel-topic", default="robot/telemetry", help="MQTT telemetry topic")
    parser.add_argument("--letter", help="CLI mode: single Code 39 character (e.g. A)")
    parser.add_argument("--action", choices=list(ACTION_LABELS.keys()), help="CLI mode: target action")
    args = parser.parse_args()

    if args.letter and args.action:
        client = build_mqtt_client(args.host, args.port, args.tel_topic)
        payload = proto.encode_mapping(args.letter.upper(), args.action)
        info = client.publish(args.cmd_topic, payload=payload, qos=0)
        info.wait_for_publish(timeout=2.0)
        client.loop_stop()
        client.disconnect()
        print(f"Mapped *{args.letter.upper()}* -> {args.action} (payload={payload.hex()})")
        return

    run_gui(args.host, args.port, args.cmd_topic, args.tel_topic)


if __name__ == "__main__":
    main()