"""CSC16 wire tag3, feature revisions 1/2/3; revision3 types no-return samples.

Full telemetry has1075 meaningful bits in135 bytes (five checked pad bits).
Archived128-byte revision1,105-byte v3,102-byte v2 and26-byte frames remain readable.
"""
SYMBOLS = "0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ-* "
ACTIONS = ("LINE_FOLLOW", "STRAIGHT", "TURN_LEFT", "TURN_RIGHT", "UTURN_LEFT", "UTURN_RIGHT", "STOP")
NAV_STATES = ("DISARMED", "READY", "FOLLOW", "BARCODE", "OBSTACLE_STOP", "SCAN", "BYPASS", "RECOVERY", "FAULT", "MANUAL_READY", "MANUAL_ARMED", "MANUAL_DRIVING", "LINE_TEST_READY", "LINE_TEST_RUN", "LINE_TEST_DONE", "BODY_SCAN")
LINE_STATES = ("UNKNOWN", "ON_TRACK", "LEFT", "RIGHT", "LOST", "JUNCTION")
HUMP_STATES = ("IDLE", "CLIMBING", "DESCENDING")
MOTION_EVENTS = ("STATIONARY", "MOVING", "ACCELERATING", "TURNING", "CLIMBING_HUMP", "DESCENDING_HUMP", "SUDDEN_IMPACT", "HUMP_INCOMPLETE")
WIRE_VERSION = 3
FIELDS = (("sequence",16),("action",3),("running",1),("manual",1),("obstacle",1),
          ("l",1),("r",1),("barcode",6),("calibrated",1),("valid",1),
          ("left_speed",11),("right_speed",11),("left_target",11),("right_target",11),
          ("left_pwm",8),("right_pwm",8),("distance",9),("faults",5),
          ("left_count",32),("right_count",32),("left_invalid",16),("right_invalid",16))
FULL_FIELDS = (
    ("version",2),("simulator",1),("session_id",32),("sequence",16),("uptime_ms",32),
    ("telemetry_period_offset",14),("action",3),("running",1),("nav_state",4),("line_state",3),
    ("safety_stop",1),("motor_stopped",1),("motion_busy",1),("motion_failed",1),
    ("l",1),("r",1),("barcode",6),("calibrated",1),("valid",1),
    ("left_speed",11),("right_speed",11),("left_target",11),("right_target",11),
    ("distance",9),("range_valid",1),("range_age_ms",16),
    ("faults",5),("left_count",32),("right_count",32),("left_invalid",16),("right_invalid",16),
    ("left_distance_mm",32),("right_distance_mm",32),("imu_flags",8),
    ("pitch_cd",15),("roll_cd",16),("heading_cd",16),("turn_ddps",14),
    ("hump_state",2),("motion_event",3),("current_height_mm",11),("last_height_mm",10),
    ("maximum_height_mm",10),("imu_age_ms",16),("profile_ready",1),("profile_valid",1),
    ("width_valid",1),("scan_phase",2),("scan_angle_deg",8),("closest_distance_cm",9),
    ("closest_angle_deg",8),("apparent_width_cm",10),("left_clearance_cm",9),
    ("right_clearance_cm",9),("profile_sequence",16),("completed_humps",32),("impact_count",32),
) + tuple((f"scan_{i}",9) for i in range(13)) + (("ultrasonic_enabled",1),("profile_age_ms",16),("line_age_ms",16),("motion_age_ms",16),("barcode_dropped_edges",32),("height_valid",1),("height_source",1))
V2_FIELDS = FULL_FIELDS
FULL_FIELDS += (("manual_test_enabled",1),("start_blockers",14),("diagnostic_scan",1),
                ("scan_status",3),("scan_valid_rays",4),("apparent_width_available",1))
V3_FIELDS = FULL_FIELDS
# Exact-length feature revision; preserve the v3 prefix/header and heartbeat.
FULL_FIELDS += (("feature_revision",2),("auto_scan_enabled",1),("auto_scan_period_offset",7),
    ("auto_scan_state",3),("scan_duration_ms",16),("scan_elapsed_ms",16),("scan_progress",5),
    ("servo_pwm_status",3),("servo_pulse_us",12),("imu_calibration_status",3),
    ("imu_calibration_progress",8),("imu_calibration_retained",1),("imu_calibration_sequence",16),
    ("imu_calibration_reason",3),("imu_calibration_bias_x",9),("imu_calibration_bias_y",9),
    ("imu_calibration_bias_z",9),("manual_result_valid",1),("manual_result",4),
    ("manual_result_sequence",16),("wifi_connected",1),("mqtt_connected",1),("wifi_phase",3),("ip_addr",32),
    ("scan_pwm_fault",1))
REV1_FIELDS = FULL_FIELDS
FULL_FIELDS += (("scan_targeted",1),("fine_start_offset",7)) + tuple((f"fine_{i}",9) for i in range(5))
FULL_BITS = sum(bits for _,bits in FULL_FIELDS)
FULL_BYTES = (FULL_BITS+7)//8
HEARTBEAT_FIELDS = (("version",2),("simulator",1),("online",1),("session_id",32),("sequence",16),("uptime_ms",32))
HEARTBEAT_BYTES = 11


def _pack(fields, values):
    value = offset = 0
    for name,bits in fields:
        item = values[name]
        if not isinstance(item,int) or not 0 <= item < 1 << bits:
            raise ValueError(f"{name} does not fit {bits} bits")
        value |= item << offset
        offset += bits
    return value.to_bytes((offset+7)//8,"little")


def _unpack(fields, payload):
    bits = sum(width for _,width in fields)
    if len(payload) != (bits+7)//8:
        raise ValueError("Incorrect binary frame length")
    value = int.from_bytes(payload,"little")
    if value >> bits: raise ValueError("Nonzero reserved padding")
    result = {}
    for name,width in fields:
        result[name] = value & ((1 << width)-1)
        value >>= width
    return result


def _vehicle(result):
    if result["action"] >= len(ACTIONS) or result["barcode"] not in (*range(39),63):
        raise ValueError("Invalid action/barcode")
    for name in ("left_speed","right_speed","left_target","right_target"):
        if result[name] > 2000: raise ValueError("Speed outside +/-100.0 cm/s")
        result[name] = (result[name]-1000)/10
    for name in ("left_pwm","right_pwm"):
        if name not in result: continue
        if result[name] > 200: raise ValueError("PWM outside +/-100%")
        result[name] -= 100
    if result["distance"] > 400: raise ValueError("Distance outside 0..400 cm")
    result["act"] = ACTIONS[result["action"]] if result["running"] or result.get("manual") else "STANDBY"
    result["code"] = SYMBOLS[result["barcode"]] if result["barcode"] != 63 else "NONE"
    return result


def decode_telemetry(payload):
    """Return engineering units after exact-length, padding and range checks."""
    if len(payload) == 26:
        result = _vehicle(_unpack(FIELDS,payload))
        result.update(version=1,source="legacy",session_id=0)
        return result
    legacy_v2 = len(payload) == 102
    legacy_v3 = len(payload) == 105
    revision1 = len(payload) == 128
    result = _unpack(V2_FIELDS if legacy_v2 else V3_FIELDS if legacy_v3 else REV1_FIELDS if revision1 else FULL_FIELDS,payload)
    if result["version"] != (2 if legacy_v2 else WIRE_VERSION): raise ValueError("Unsupported protocol version")
    if not legacy_v2 and result["scan_valid_rays"] > 13: raise ValueError("Invalid valid-ray count")
    if not legacy_v2 and not legacy_v3:
        if result["feature_revision"] not in ((1,) if revision1 else (2,3)): raise ValueError("Unsupported feature revision/length")
        for name, maximum in (("auto_scan_period_offset",118),("scan_progress",18),
                ("servo_pwm_status",5),("servo_pulse_us",2500),("imu_calibration_status",5),
                ("imu_calibration_progress",200),("wifi_phase",6)):
            if result[name] > maximum: raise ValueError(f"Invalid {name}")
        result["auto_scan_period_ms"] = 1000 + 500 * result.pop("auto_scan_period_offset")
        for name in ("imu_calibration_bias_x", "imu_calibration_bias_y", "imu_calibration_bias_z"):
            if result[name] > 306: raise ValueError("Invalid calibration bias")
            result[name] -= 153
    result["source"] = "simulator" if result.pop("simulator") else "pico"
    if result["nav_state"] >= len(NAV_STATES) or result["line_state"] >= len(LINE_STATES):
        raise ValueError("Invalid navigation/line state")
    result["telemetry_period_ms"] = result.pop("telemetry_period_offset")+100
    if result["telemetry_period_ms"] > 10000: raise ValueError("Invalid telemetry period")
    _vehicle(result)
    if 9 <= result["nav_state"] <= 11:
        result["manual"] = 1
        result["act"] = "MANUAL TEST"
    elif 12 <= result["nav_state"] <= 14:
        result["manual"] = 0
        result["act"] = {12: "STANDBY", 13: "LINE FOLLOW TEST", 14: "TEST ENDED"}[result["nav_state"]]
    elif result["nav_state"] == 15:
        result["manual"] = 0
        result["act"] = "BODY SCAN" if result["running"] else "BODY SCAN · LOCAL START"
    for name in ("left_distance_mm","right_distance_mm"):
        if result[name] & 0x80000000: result[name] -= 0x100000000
    for name,maximum,offset in (("pitch_cd",18000,9000),("roll_cd",36000,18000),
        ("heading_cd",35999,0),("turn_ddps",14400,7200),("current_height_mm",2000,1000),
        ("last_height_mm",1000,0),("maximum_height_mm",1000,0)):
        if result[name] > maximum: raise ValueError(f"Invalid {name}")
        result[name] -= offset
    if result["hump_state"] >= len(HUMP_STATES) or result["motion_event"] >= len(MOTION_EVENTS):
        raise ValueError("Invalid IMU state")
    for name in ("closest_distance_cm","left_clearance_cm","right_clearance_cm"):
        if result[name] > 400: raise ValueError("Invalid ultrasonic distance")
    if result["scan_angle_deg"] > 180 or result["closest_angle_deg"] > 180 or result["apparent_width_cm"] > 800:
        raise ValueError("Invalid obstacle profile")
    result["scan_distances_cm"] = [result.pop(f"scan_{i}") for i in range(13)]
    max_sample = 401 if result.get("feature_revision") == 3 else 400
    if any(distance > max_sample for distance in result["scan_distances_cm"]):
        raise ValueError("Invalid profile return")
    result["scan_no_return_mask"] = sum(1 << i for i,v in enumerate(result["scan_distances_cm"]) if v == 401)
    result["scan_distances_cm"] = [v if v <= 400 else 0 for v in result["scan_distances_cm"]]
    if "fine_start_offset" in result:
        fine = [result.pop(f"fine_{i}") for i in range(5)]
        offset = result.pop("fine_start_offset")
        if offset > 101 or any(value > max_sample for value in fine) or (not offset and any(fine)):
            raise ValueError("Invalid fine-scan window/return")
        result["fine_start_deg"] = offset + 29 if offset else 0
        result["fine_no_return_mask"] = sum(1 << i for i,v in enumerate(fine) if v == 401)
        result["fine_distances_cm"] = [v if v <= 400 else 0 for v in fine]
    result.update(pitch_deg=result["pitch_cd"]/100,roll_deg=result["roll_cd"]/100,
        heading_deg=result["heading_cd"]/100,turn_rate_dps=result["turn_ddps"]/10,
        state=NAV_STATES[result["nav_state"]],barcode=result["code"],line_left=result["l"],line_right=result["r"],
        left_speed_mps=result["left_speed"]/100,right_speed_mps=result["right_speed"]/100,
        left_distance_m=result["left_distance_mm"]/1000,right_distance_m=result["right_distance_mm"]/1000,
        hump_peak_m=result["maximum_height_mm"]/1000,obstacle_distance_cm=result["distance"])
    return result


def encode_telemetry(data):
    """PC reference encoder. Simulated data carries a dedicated source bit."""
    result = {name:0 for name,_ in FULL_FIELDS}
    result.update(data)
    result["version"] = WIRE_VERSION
    result["feature_revision"] = data.get("feature_revision", 2)
    if result["feature_revision"] not in (1,2,3): raise ValueError("Unsupported feature revision")
    auto_period = data.get("auto_scan_period_ms", 2000)
    if type(auto_period) is not int or not 1000 <= auto_period <= 60000 or auto_period % 500:
        raise ValueError("Auto scan period must be 1000..60000 ms in 500 ms steps")
    result["auto_scan_period_offset"] = (auto_period - 1000)//500
    for name in ("imu_calibration_bias_x", "imu_calibration_bias_y", "imu_calibration_bias_z"):
        result[name] = data.get(name, 0) + 153
    source = data.get("source","simulator")
    if source not in ("pico","simulator"): raise ValueError("Invalid source")
    result["simulator"] = int(source == "simulator")
    result["telemetry_period_offset"] = int(data.get("telemetry_period_ms",200))-100
    result["barcode"] = data.get("barcode",data.get("code",63))
    if isinstance(result["barcode"],str):
        result["barcode"] = SYMBOLS.index(result["barcode"]) if result["barcode"] in SYMBOLS else 63
    result["action"] = data.get("action",6)
    if isinstance(result["action"],str): result["action"] = ACTIONS.index(result["action"])
    for name in ("left_speed","right_speed","left_target","right_target"):
        result[name] = round(data.get(name,0)*10)+1000
    for name in ("left_pwm","right_pwm"): result[name] = int(data.get(name,0))+100
    for name in ("left_distance_mm","right_distance_mm"):
        number = int(data.get(name,0))
        if not -0x80000000 <= number <= 0x7fffffff: raise ValueError("Distance outside signed32 range")
        result[name] = number & 0xffffffff
    for name,engineering,scale,offset in (("pitch_cd","pitch_deg",100,9000),
        ("roll_cd","roll_deg",100,18000),("heading_cd","heading_deg",100,0),
        ("turn_ddps","turn_rate_dps",10,7200),("current_height_mm","current_height_mm",1,1000)):
        result[name] = round(data.get(engineering,0)*scale)+offset
    scan = data.get("scan_distances_cm",[0]*13)
    if len(scan) != 13: raise ValueError("Expected 13 profile returns")
    for i,item in enumerate(scan): result[f"scan_{i}"] = int(item)
    fine = data.get("fine_distances_cm",[0]*5)
    if len(fine) != 5: raise ValueError("Expected five fine-scan returns")
    start = data.get("fine_start_deg", 0)
    if type(start) is not int or (start and not 30 <= start <= 130):
        raise ValueError("Fine start must be absent or 30..130 degrees")
    result["fine_start_offset"] = start - 29 if start else 0
    for i,item in enumerate(fine): result[f"fine_{i}"] = int(item)
    if any(type(item) is not int for item in fine): raise ValueError("Fine distances must be integer centimetres")
    for name, size, prefix, samples in (("scan_no_return_mask",13,"scan",scan),
                                      ("fine_no_return_mask",5,"fine",fine)):
        mask = data.get(name,0)
        if type(mask) is not int or not 0 <= mask < 1 << size:
            raise ValueError("Invalid no-return evidence mask")
        if mask and result["feature_revision"] != 3:
            raise ValueError("No-return evidence requires feature revision3")
        for i,item in enumerate(samples):
            if item == 401:
                raise ValueError("Use the explicit no-return mask, never 401 centimetres")
            if mask & (1 << i):
                if item != 0: raise ValueError("No-return evidence conflicts with measured distance")
                result[f"{prefix}_{i}"] = 401
    if result["feature_revision"] == 1 and (start or any(fine) or result.get("scan_targeted")):
        raise ValueError("Fine scan requires feature revision2")
    packet = _pack(REV1_FIELDS if result["feature_revision"] == 1 else FULL_FIELDS,result)
    decode_telemetry(packet)
    return packet


def encode_command(name, value_ms=None):
    if name == "REQUEST_STATUS": return b"\x00"
    if name == "REQUEST_SCAN": return b"\x04"
    if name == "CALIBRATE_IMU": return b"\x08"
    if name == "ARM_START": return b"\x10"
    if name == "DISARM_STOP": return b"\x14"
    if name == "MAP":
        if not isinstance(value_ms, dict) or set(value_ms) != {"code", "action"}:
            raise ValueError("MAP requires code and action")
        return encode_mapping(value_ms["code"], value_ms["action"])
    if name == "SET_AUTO_SCAN":
        if not isinstance(value_ms, dict) or set(value_ms) != {"enabled", "period_ms"}:
            raise ValueError("Auto scan requires enabled and period_ms")
        period, enabled = value_ms["period_ms"], value_ms["enabled"]
        if type(enabled) not in (bool,int) or enabled not in (0,1): raise ValueError("Invalid enable flag")
        if type(period) is not int or not 1000 <= period <= 60000 or period % 500:
            raise ValueError("Auto scan period must be 1000..60000 ms in 500 ms steps")
        return (12 | int(enabled) << 4 | ((period-1000)//500) << 5).to_bytes(2, "little")
    if name == "SET_TELEMETRY_RATE":
        if not isinstance(value_ms,int) or isinstance(value_ms,bool) or not 100 <= value_ms <= 10000:
            raise ValueError("Telemetry period must be 100..10000 ms")
        return (1 | ((value_ms-100)<<2)).to_bytes(2,"little")
    if name == "MAP":
        if not isinstance(value_ms, dict) or set(value_ms) != {"code", "action"}:
            raise ValueError("MAP requires code and action")
        return encode_mapping(value_ms["code"], value_ms["action"])
    raise ValueError("Only diagnostic/configuration commands are supported")


def decode_command(payload):
    if payload == b"\x00": return {"command":"REQUEST_STATUS"}
    if payload == b"\x04": return {"command":"REQUEST_SCAN"}
    if payload == b"\x08": return {"command":"CALIBRATE_IMU"}
    if len(payload) != 2: raise ValueError("Invalid command length")
    value = int.from_bytes(payload,"little")
    if value & 15 == 12 and not value >> 12 and value >> 5 <= 118:
        return {"command":"SET_AUTO_SCAN", "enabled":bool((value >> 4)&1),
                "period_ms":1000+500*(value >> 5)}
    if value & 3 == 1:
        period = (value >> 2)+100
        if period > 10000: raise ValueError("Invalid telemetry period")
        return {"command":"SET_TELEMETRY_RATE","value_ms":period}
    if value & 3 == 2 and value >> 11 == 0:
        code,action = (value>>2)&63,(value>>8)&7
        if code < 39 and action < len(ACTIONS):
            return {"command":"MAP","code":SYMBOLS[code],"action":ACTIONS[action]}
    raise ValueError("Invalid diagnostic/configuration command")


def encode_mapping(code, action):
    if code not in SYMBOLS or action not in ACTIONS: raise ValueError("Invalid mapping")
    return (2 | (SYMBOLS.index(code)<<2) | (ACTIONS.index(action)<<8)).to_bytes(2,"little")


def encode_heartbeat(session_id, sequence, uptime_ms, status="online", source="pico"):
    if status not in ("online","offline") or source not in ("pico","simulator"):
        raise ValueError("Invalid heartbeat status/source")
    return _pack(HEARTBEAT_FIELDS,dict(version=WIRE_VERSION,simulator=int(source=="simulator"),
        online=int(status=="online"),session_id=session_id,sequence=sequence,uptime_ms=uptime_ms))


def decode_heartbeat(payload):
    result = _unpack(HEARTBEAT_FIELDS,payload)
    if result.pop("version") not in (2,WIRE_VERSION): raise ValueError("Unsupported heartbeat version")
    result["source"] = "simulator" if result.pop("simulator") else "pico"
    result["status"] = "online" if result.pop("online") else "offline"
    return result
