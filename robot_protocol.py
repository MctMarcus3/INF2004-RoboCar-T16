"""Minimum-bit vehicle protocol. Field bits are LSB-first; frame = 26 bytes."""
SYMBOLS = "0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ-* "
ACTIONS = ("LINE_FOLLOW", "STRAIGHT", "TURN_LEFT", "TURN_RIGHT", "UTURN_LEFT", "UTURN_RIGHT", "STOP")
FIELDS = (("sequence",16),("action",3),("running",1),("manual",1),("obstacle",1),
          ("l",1),("r",1),("barcode",6),("calibrated",1),("valid",1),
          ("left_speed",11),("right_speed",11),("left_target",11),("right_target",11),
          ("left_pwm",8),("right_pwm",8),("distance",9),("faults",5),
          ("left_count",32),("right_count",32),("left_invalid",16),("right_invalid",16))
def decode_telemetry(payload):
    if len(payload) != 26 or payload[-1] & 0xfc:
        raise ValueError("Expected 26-byte vehicle frame with zero padding")
    value = int.from_bytes(payload,"little")
    result = {}
    for name,bits in FIELDS:
        result[name] = value & ((1<<bits)-1)
        value >>= bits
    if result["action"] >= len(ACTIONS) or result["barcode"] not in (*range(39),63):
        raise ValueError("Invalid action/barcode")
    for name in ("left_speed","right_speed","left_target","right_target"):
        if result[name] > 2000: raise ValueError("Speed outside +/-100.0 cm/s")
        result[name] = (result[name]-1000)/10
    for name in ("left_pwm","right_pwm"):
        if result[name] > 200: raise ValueError("PWM outside +/-100%")
        result[name] -= 100
    if result["distance"] > 400: raise ValueError("Distance outside 0..400 cm")
    result["act"] = ACTIONS[result["action"]] if result["running"] or result["manual"] else "STANDBY"
    result["code"] = SYMBOLS[result["barcode"]] if result["barcode"] != 63 else "NONE"
    return result

def encode_command(name):
    names = {"STOP":0,"START":1,"RUN":1,"RESUME":1,"STRAIGHT":2,"LEFT":3,
             "RIGHT":4,"UTURN_L":5,"UTURN_R":6}
    return bytes((names[name],))

def encode_mapping(code, action):
    value = 7 | (SYMBOLS.index(code)<<3) | (ACTIONS.index(action)<<9)
    return value.to_bytes(2,"little")
