"""Apply a Wi-Fi/MQTT profile to the Pico over USB; never log credentials."""
import argparse
import getpass
import os
import time
import serial
from common import Settings, ascii_field
from credential_store import load_passwords, profile_identity


def encode_profile(settings, password="", wifi_password=""):
    settings.validate_robot()
    ascii_field(password, "MQTT password", 63)
    ascii_field(wifi_password, "Wi-Fi password", 63)
    if settings.wifi_auth == 1 and not 8 <= len(wifi_password) <= 63:
        raise ValueError("WPA2 personal password must contain 8-63 ASCII characters")
    if settings.wifi_auth == 0 and wifi_password:
        raise ValueError("Open Wi-Fi must use an empty Wi-Fi password")
    if password and not settings.username:
        raise ValueError("Enter an MQTT username when supplying its password")
    fields = [settings.wifi_ssid, wifi_password, settings.host, settings.username,
              password, settings.telemetry_topic, settings.heartbeat_topic, settings.command_topic]
    parts = [value.encode("ascii").hex() or "-" for value in fields]
    parts.insert(2, str(settings.wifi_auth))
    parts.insert(4, str(settings.port))
    encoded = ("ROBOCFG1 " + " ".join(parts) + "\n").encode("ascii")
    if len(encoded) >= 1600:
        raise ValueError("Profile exceeds the USB framing limit")
    return encoded


def transact(port, command, expected_prefix, timeout=12):
    """Read only the defined ACK; do not expose arbitrary serial output."""
    accepted = {b"ROBOCFG": {b"ROBOCFG OK RAM", b"ROBOCFG OK SAVED"},
                b"ROBOSAVE": {b"ROBOSAVE OK SAVED"},
                b"ROBOSONAR": {b"ROBOSONAR OK"},
                b"ROBOPAN": {b"ROBOPAN OK HOLD", b"ROBOPAN OK RELEASE"}}.get(expected_prefix, set())
    if not accepted:
        raise ValueError("Unsupported USB operation")
    with serial.Serial(port, 115200, timeout=.15, write_timeout=2) as connection:
        connection.reset_input_buffer()
        connection.write(command)
        connection.flush()
        deadline = time.monotonic() + timeout
        pending = bytearray()
        while time.monotonic() < deadline:
            pending.extend(connection.read(256))
            if len(pending) > 8192:
                pending = pending[-4096:]
            while b"\n" in pending:
                line, _, remainder = pending.partition(b"\n")
                pending = bytearray(remainder)
                line = bytes(line).strip()
                if line in accepted:
                    return line.decode("ascii")
                if line == expected_prefix + b" ERROR":
                    raise ValueError("Robot rejected the request; check its state and profile values")
        raise TimeoutError("No robot acknowledgement. Check COM port, USB data cable and firmware; close other serial monitors")


def apply_profile(port, settings, password="", wifi_password=""):
    return transact(port, encode_profile(settings, password, wifi_password), b"ROBOCFG")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True, help="Pico USB CDC port, e.g. COM5")
    parser.add_argument("--config", default="config.example.json")
    parser.add_argument("--save", action="store_true", help="Persist accepted settings while disarmed")
    args = parser.parse_args()
    settings = Settings.load(args.config)
    saved_passwords = load_passwords(args.config, profile_identity(settings)) or {}
    wifi_password = os.environ.get("ROBOT_WIFI_PASSWORD")
    if wifi_password is None:
        wifi_password = saved_passwords.get("wifi_password")
    if settings.wifi_auth == 1 and wifi_password is None:
        wifi_password = getpass.getpass("Robot Wi-Fi password: ")
    password = os.environ.get("ROBOT_MQTT_PASSWORD")
    if password is None:
        password = saved_passwords.get("mqtt_password")
    if settings.username and password is None:
        password = getpass.getpass("Broker password: ")
    apply_profile(args.port, settings, password or "", wifi_password or "")
    print("Profile accepted in robot RAM. This confirms configuration acceptance, not Wi-Fi or broker connectivity.")
    if args.save:
        print(transact(args.port, b"ROBOSAVE\n", b"ROBOSAVE"))
    else:
        print("Use Save on robot or --save to request persistence while disarmed.")


if __name__ == "__main__":
    try:
        main()
    except (ValueError, OSError, TimeoutError, serial.SerialException) as exc:
        raise SystemExit(str(exc))
