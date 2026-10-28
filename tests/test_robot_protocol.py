import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from robot_protocol import decode_telemetry, decode_command, encode_command, encode_mapping
p=bytes.fromhex("aa556edc00803efae803b509f9e359d14860ea72fb870c951d02")
s=decode_telemetry(p)
assert s["sequence"]==0x55aa and s["act"]=="STOP" and s["code"]=="S"
assert s["left_speed"]==-100 and s["right_speed"]==100
assert s["right_target"]==-50 and s["left_pwm"]==-20 and s["right_pwm"]==55
assert s["left_count"]==0x12345678 and s["right_count"]==0xfedcba98
assert s["left_invalid"]==0x4321 and s["right_invalid"]==0x8765
assert encode_command("REQUEST_STATUS")==bytes([0])
assert encode_command("SET_TELEMETRY_RATE",200)==bytes([0x91,0x01])
assert encode_command("CALIBRATE_IMU") == bytes([8])
assert decode_command(bytes([8])) == {"command": "CALIBRATE_IMU"}
assert encode_command("SET_AUTO_SCAN", {"enabled": True, "period_ms": 2000}) == bytes([0x5c, 0])
assert decode_command(bytes([0x5c, 0])) == {"command": "SET_AUTO_SCAN", "enabled": True, "period_ms": 2000}
for payload in (bytes([12]), bytes([8,0]), bytes([0x0c,0x10]), bytes([0xec,0x0e])):
    try: decode_command(payload)
    except ValueError: pass
    else: raise AssertionError("Invalid auto-scan/calibration command accepted")
for forbidden in ("STOP","RUN","LEFT","RIGHT","STRAIGHT"):
    try: encode_command(forbidden)
    except ValueError: pass
    else: raise AssertionError("Remote motion command accepted")
assert encode_mapping("A","TURN_LEFT")==bytes([0x2a,0x02])
for bad in (b"",p[:-1],p[:-1]+bytes([255])):
    try: decode_telemetry(bad)
    except ValueError: pass
    else: raise AssertionError("invalid frame accepted")
print("PC vehicle decoder: C golden frame, commands, mappings and padding validation passed.")
