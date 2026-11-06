"""Read the latest ECHO timing over USB; no settings or movement commands."""
import argparse
from pathlib import Path
import re
import sys
import time
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"telemetry_gui"))
import serial

STATUS = {1:"measured distance",2:"no rising edge",3:"completed out-of-range pulse",
          4:"missing falling edge",5:"malformed short pulse",6:"canceled/stale transaction"}
parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument("--port",default="/dev/cu.usbmodemMTK3PICO1")
args=parser.parse_args()
if not Path(args.port).exists():
    raise SystemExit("Pico USB serial port is unavailable. Connect its USB data cable in normal running mode; BOOTSEL mode has no serial port.")
pattern=re.compile(rb"ROBOECHO status=(\d+) pulse_us=(\d+) elapsed_us=(\d+) age_ms=(\d+)")
with serial.Serial(args.port,115200,timeout=.15,write_timeout=2) as connection:
    connection.reset_input_buffer()
    connection.write(b"ROBOECHO\n")
    deadline=time.monotonic()+4
    while time.monotonic()<deadline:
        line=connection.readline(512).strip()
        match=pattern.fullmatch(line)
        if match:
            status,pulse,elapsed,age=map(int,match.groups())
            print(f"ECHO: {STATUS.get(status,'unknown')} · pulse {pulse} us · transaction {elapsed} us · age {age} ms")
            break
        if line==b"ROBOECHO UNAVAILABLE":
            raise SystemExit("No completed ECHO observation is available yet.")
    else:
        raise SystemExit("No timing reply. Flash the open-space revision, check USB port and close other serial monitors.")
