"""Compact bounded firmware diagnostics, independent of robot liveness frames.

Magic0xD4 identifies this exact diagnostic schema. LSB-first header is110bits:
magic8/session32/sequence16/uptime32/kind4/severity2/cumulative_dropped16.
Each kind has a fixed checked payload; all final padding bits must be zero.
No strings, credentials, arbitrary memory or C struct layouts are transmitted.
"""
MAGIC = 0xD4
MAX_BYTES = 48
SEVERITIES = ("DEBUG", "INFO", "WARNING", "ERROR")
MANUAL_STOP_REASONS = (
    "", "Physical GP21 pressed", "Pico Wi-Fi link lost", "Pico broker connection lost",
    "500 ms command watchdog expired", "No valid forward echo", "Forward range expired",
    "Forward range at or below 15 cm", "Sonar is scanning or away from forward",
    "Motion fault reported by wheel control", "Encoder feedback invalid or uncalibrated",
    "Motion, navigation, or line-task data stale", "IMU invalid, calibrating, or impact latched",
    "Ultrasonic acquisition disabled", "Servo PWM fault", "Robot safety interlock")
HEADER = (("magic",8,0,255),("session_id",32,1,0xffffffff),
          ("sequence",16,0,65535),("uptime_ms",32,0,0xffffffff),
          ("kind",4,1,15),("severity",2,0,3),("dropped",16,0,65535))

SCHEMAS = {
 1: ("network", "link_status", (
     ("wifi_connected",1,0,1),("mqtt_connected",1,0,1),("wifi_phase",3,0,6),("ip_addr",32,0,0xffffffff))),
 2: ("motors", "wheel_feedback", (
     ("left_target_dcms",11,-1000,1000),("right_target_dcms",11,-1000,1000),
     ("left_speed_dcms",11,-1000,1000),("right_speed_dcms",11,-1000,1000),
     ("left_pwm_percent",8,-100,100),("right_pwm_percent",8,-100,100),
     ("left_encoder_count",32,0,0xffffffff),("right_encoder_count",32,0,0xffffffff),
     ("left_invalid",16,0,65535),("right_invalid",16,0,65535),
     ("motor_stopped",1,0,1),("motion_busy",1,0,1),("motion_failed",1,0,1),
     ("encoder_valid",1,0,1),("encoder_calibrated",1,0,1),
     ("deadline_misses",32,0,0xffffffff),("max_execution_us",32,0,0xffffffff))),
 3: ("line", "ir_barcode", (
     ("left_ir",1,0,1),("right_ir",1,0,1),("line_state",3,0,5),("barcode",6,0,63),
     ("barcode_sequence",16,0,65535),("dropped_edges",32,0,0xffffffff),("age_ms",16,0,65535))),
 4: ("imu", "orientation_health", (
     ("flags",8,0,255),("pitch_cd",15,-9000,9000),("roll_cd",16,-18000,18000),
     ("heading_cd",16,0,35999),("turn_ddps",14,-7200,7200),("acceleration_mg",14,0,14188),
     ("state",7,0,127),("current_height_mm",11,-1000,1000),("last_height_mm",10,0,1000),
     ("maximum_height_mm",10,0,1000),("height_valid",1,0,1),("height_source",1,0,1),
     ("read_errors",32,0,0xffffffff),("deadline_misses",32,0,0xffffffff),
     ("max_execution_us",32,0,0xffffffff),("max_release_lateness_us",32,0,0xffffffff),("age_ms",16,0,65535))),
 5: ("navigation", "state_safety", (
     ("nav_state",4,0,15),("action",3,0,6),("running",1,0,1),("manual",1,0,1),
     ("safety_stop",1,0,1),("faults",5,0,31),("start_blockers",14,0,16383),
     ("control_epoch",32,0,0xffffffff),("motion_sequence",16,0,65535),
     ("profile_sequence",16,0,65535),("scan_request_sequence",16,0,65535))),
 6: ("ultrasonic", "raw_echo", (
     ("angle_deg",8,0,180),("phase",2,0,3),("raw_cm",9,0,401),("attempt",3,1,5))),
 7: ("ultrasonic", "filtered_ray", (
     ("angle_deg",8,0,180),("phase",2,0,3),("filtered_cm",9,0,400),
     ("valid_samples",2,0,3),("attempts",3,1,5))),
 8: ("ultrasonic", "profile_decision", (
     ("scan_status",3,0,7),("valid_rays",4,0,13),("closest_cm",9,0,400),
     ("closest_angle_deg",8,0,180),("acoustic_width_cm",10,0,800),
     ("left_clearance_cm",9,0,400),("right_clearance_cm",9,0,400),
     ("profile_valid",1,0,1),("physical_width_valid",1,0,1),
     ("acoustic_width_available",1,0,1),("age_ms",16,0,65535),("profile_sequence",16,0,65535))),
 9: ("commands", "command_outcome", (
     ("opcode",2,0,3),("operation",6,0,63),("outcome",2,0,3),("command_sequence",16,0,65535))),
 10: ("system", "diagnostic_queue", (("queued",6,0,32),("dropped",16,0,65535))),
 11: ("imu", "raw_sensor_axes", (
     ("ax_mg",14,-4096,4096),("ay_mg",14,-4096,4096),("az_mg",14,-4096,4096),
     ("mx_mgauss",13,-2089,2089),("my_mgauss",13,-2089,2089),("mz_mgauss",13,-2089,2089),
     ("valid",1,0,1))),
 12: ("imu", "motion_hump_event", (
     ("flags",8,0,255),("state",7,0,127),("completed_humps",32,0,0xffffffff),("impact_count",32,0,0xffffffff))),
 13: ("ultrasonic", "body_scan_ray", (
     ("run",16,0,65535),("index",5,0,30),("target_ddeg",11,-900,900),
     ("left_mm",12,-2000,2000),("right_mm",12,-2000,2000),("heading_cd",16,0,35999),
     ("packed_cm",9,0,401),("valid_samples",2,0,3),("attempts",3,1,5))),
 14: ("navigation", "body_scan_state", (
     ("mode",1,1,2),("phase",3,0,7),("reason",4,0,13),("run",16,0,65535),
     ("index",5,0,31),("expected_rays",5,5,31),("track_mm",9,50,400),
     ("span_ddeg",10,100,750),("elapsed_ms",17,0,120000))),
 15: ("ultrasonic", "edge_probes",
      (("profile_sequence",16,0,65535),("mask",12,1,4095)) +
      tuple((f"probe_{angle}",9,0,401) for angle in range(35,146,10))),
}


def is_diagnostic(payload):
    """Routing hint only; decode_diagnostic performs exact validation."""
    return isinstance(payload,(bytes,bytearray)) and 14 <= len(payload) <= MAX_BYTES and payload[0] == MAGIC


def _pack(fields, values):
    word = offset = 0
    for name,bits,minimum,maximum in fields:
        value = values[name]
        if type(value) is not int or not minimum <= value <= maximum:
            raise ValueError(f"Diagnostic {name} outside {minimum}..{maximum}")
        word |= (value-minimum) << offset
        offset += bits
    return word,offset


def encode_diagnostic(kind, fields, *, session_id=1, sequence=0, uptime_ms=0,
                      severity="DEBUG", dropped=0):
    """PC reference encoder for isolated fixtures; never a robot command."""
    if kind not in SCHEMAS: raise ValueError("Unknown diagnostic kind")
    if severity not in SEVERITIES: raise ValueError("Unknown diagnostic severity")
    # Header integers except session are direct; session range validation is
    # nonzero but its32bits retain the actual value rather than an offset.
    header=dict(magic=MAGIC,session_id=session_id,sequence=sequence,uptime_ms=uptime_ms,
                kind=kind,severity=SEVERITIES.index(severity),dropped=dropped)
    header_fields=tuple((n,b,0 if n in ("session_id","kind") else lo,hi) for n,b,lo,hi in HEADER)
    if type(session_id) is not int or session_id == 0: raise ValueError("Nonzero session required")
    word,offset=_pack(header_fields,header)
    schema=SCHEMAS[kind][2]
    if set(fields)!=set(name for name,_,_,_ in schema): raise ValueError("Diagnostic fields mismatch")
    body,bits=_pack(schema,fields)
    packet=(word | (body << offset)).to_bytes((offset+bits+7)//8,"little")
    decode_diagnostic(packet)
    return packet


def decode_diagnostic(payload):
    if not is_diagnostic(payload): raise ValueError("Invalid diagnostic marker or length")
    word=int.from_bytes(payload,"little")
    header={}
    offset=0
    for name,bits,minimum,maximum in HEADER:
        value=(word>>offset)&((1<<bits)-1)
        if not minimum <= value <= maximum: raise ValueError(f"Invalid diagnostic {name}")
        header[name]=value
        offset+=bits
    kind=header["kind"]
    if header["magic"]!=MAGIC or kind not in SCHEMAS: raise ValueError("Unsupported diagnostic kind")
    subsystem,event,schema=SCHEMAS[kind]
    total=offset+sum(bits for _,bits,_,_ in schema)
    if len(payload)!=(total+7)//8 or word>>total: raise ValueError("Diagnostic length/padding mismatch")
    fields={}
    for name,bits,minimum,maximum in schema:
        value=((word>>offset)&((1<<bits)-1))+minimum
        if value>maximum: raise ValueError(f"Invalid diagnostic {name}")
        fields[name]=value
        offset+=bits
    if kind==3 and fields["barcode"] not in (*range(39),63):
        raise ValueError("Invalid diagnostic barcode")
    if kind in (6,7):
        field="raw_cm" if kind==6 else "filtered_cm"
        if kind == 6 and fields[field] == 401:
            fields[field] = 0
            fields["range_state"] = "no_return"
        fields["valid"] = bool(fields[field])
        if not fields[field]:
            fields["rejection"] = ("clean no-return" if fields.get("range_state") == "no_return"
                                   else "invalid or insufficient echo data")
    if kind==8:
        fields["width_reason"]=("calibrated physical width" if fields["physical_width_valid"] else
            "acoustic width estimate/span available; physical width uncalibrated" if fields["acoustic_width_available"] else
            "no valid returns" if not fields["valid_rays"] else
            "single valid angular return" if fields["valid_rays"]==1 else
            "object edges unresolved; inspect raw rays, background and physical servo motion")
    if kind==9:
        operation = fields["operation"]
        if fields["opcode"] == 3 and fields["outcome"] == 3 and 9 <= operation <= 23:
            event = "robot_manual_safety_stop"
            age = fields["command_sequence"]
            fields = dict(reason_code=operation-8, reason=MANUAL_STOP_REASONS[operation-8],
                          stop_age_ms=age, stop_uptime_ms=(header["uptime_ms"]-age) & 0xffffffff
                          if age != 65535 else None)
        else:
            fields["outcome_label"]=("accepted","rejected","malformed","gated / busy")[fields["outcome"]]
    if kind==13:
        cm=fields["packed_cm"]
        if ((1 <= cm <= 400 and fields["valid_samples"] != 3) or
                (cm == 401 and (fields["valid_samples"] or fields["attempts"] != 5))):
            raise ValueError("Invalid body-scan sample evidence")
        fields["range_state"]="no_return" if cm==401 else "valid" if cm else "unknown"
    if kind == 15 and any(fields[f"probe_{angle}"] and not fields["mask"] & (1 << i)
                          for i, angle in enumerate(range(35, 146, 10))):
        raise ValueError("Unvisited edge probe contains a reading")
    if kind==14:
        mode=fields["mode"]
        if fields["expected_rays"] != (5 if mode==1 else 31) or fields["span_ddeg"] != (100 if mode==1 else 750):
            raise ValueError("Inconsistent body-scan profile")
        fields["phase_label"]=("WAIT","MOVING","SETTLING","ACQUIRING","LOGGING","RETURNING","DONE","ABORTED")[fields["phase"]]
        fields["reason_label"]=("none","local stop","link lost","encoder invalid","IMU invalid",
            "servo/sensor disabled","time/progress limit","translation/travel limit","motion fault",
            "return too close","ray logging failed","control stale","sensor fault","ownership revoked")[fields["reason"]]
    return dict(source="pico",diagnostic_version=1,session_id=header["session_id"],
                sequence=header["sequence"],uptime_ms=header["uptime_ms"],
                subsystem=subsystem,severity=SEVERITIES[header["severity"]],event=event,
                fields=fields,dropped=header["dropped"],kind=kind)


WIRE_BITS = {kind:110+sum(bits for _,bits,_,_ in schema)
             for kind,(_,_,schema) in SCHEMAS.items()}
WIRE_BYTES = {kind:(bits+7)//8 for kind,bits in WIRE_BITS.items()}
assert max(WIRE_BYTES.values()) <= MAX_BYTES
