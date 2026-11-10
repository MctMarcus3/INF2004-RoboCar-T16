"""Inspect the actual ARM ELF and UF2 without programming the attached board."""
import argparse
import datetime
import hashlib
import json
import re
from pathlib import Path
import struct
import subprocess


def read_elf(path):
    blob = path.read_bytes()
    if blob[:6] != b"\x7fELF\x01\x01":
        raise ValueError("Expected little-endian ELF32")
    header = struct.unpack_from("<16sHHIIIIIHHHHHH", blob)
    if header[2] != 40:
        raise ValueError("ELF target is not ARM")
    phoff, shoff = header[5], header[6]
    phsize, phcount, shsize, shcount, names_index = header[9:14]
    raw_sections = [struct.unpack_from("<IIIIIIIIII", blob, shoff + i * shsize)
                    for i in range(shcount)]
    names = raw_sections[names_index]
    names_blob = blob[names[4]:names[4] + names[5]]

    def string(table, offset):
        return table[offset:table.find(b"\0", offset)].decode("utf-8")

    sections = []
    symbols = {}
    for raw in raw_sections:
        name, kind, flags, address, offset, size, link, _, _, entry_size = raw
        sections.append(dict(name=string(names_blob, name), address=address,
                             size=size, flags=flags, kind=kind))
        if kind == 2:  # SHT_SYMTAB
            strings_section = raw_sections[link]
            strings = blob[strings_section[4]:strings_section[4] + strings_section[5]]
            for at in range(offset, offset + size, entry_size):
                key, value, length, info, other, index = struct.unpack_from("<IIIBBH", blob, at)
                if key:
                    symbols[string(strings, key)] = dict(address=value, size=length,
                                                         binding=info >> 4, section=index)
    segments = []
    for index in range(phcount):
        kind, offset, vma, lma, filesz, memsz, flags, align = struct.unpack_from(
            "<IIIIIIII", blob, phoff + index * phsize)
        if kind == 1:
            segments.append(dict(vma=vma, lma=lma, file_size=filesz, ram_size=memsz,
                                 file_offset=offset))
    return blob, sections, symbols, segments


def inspect(elf_path, uf2_path):
    elf, sections, symbols, segments = read_elf(elf_path)
    required = ("motor_init", "motor_set_speed", "motor_stop", "robot_diagnostics_snapshot", "robot_diagnostics_take", "usermain", "safety_task", "robocar_motion_task", "line_barcode_task",
                "buddy4_task", "navigation_task", "perception_task", "telemetry_mqtt_task",
                "buddy1_network_poll", "config_store_save", "buddy4_calibration_request_locked", "servo_read_pwm_status", "obstacle_targeted_profile")
    for name in required:
        if name not in symbols or not symbols[name]["size"]:
            raise ValueError(f"Missing integrated firmware function: {name}")
    if symbols["usermain"]["binding"] != 1:
        raise ValueError("Application usermain must override the weak kernel stub")
    for name in ("park_in_sram", "flash_program_sector"):
        address = symbols[name]["address"] & ~1
        if not 0x20000000 <= address < 0x20040000:
            raise ValueError(f"Flash-critical function is not in SRAM: {name}")
    ram_sections = [s for s in sections if s["flags"] & 2 and
                    0x20000000 <= s["address"] < 0x20040000]
    ram_total = sum(s["size"] for s in ram_sections)
    flash_segments = [s for s in segments if 0x10000000 <= s["lma"] < 0x10200000]
    flash_end = max(s["lma"] + s["file_size"] for s in flash_segments)
    if flash_end > 0x101FE000:
        raise ValueError("ELF overlaps reserved connection-profile flash sectors")
    uf2 = uf2_path.read_bytes()
    if not uf2 or len(uf2) % 512:
        raise ValueError("Invalid UF2 block length")
    targets, blocks, programmed = set(), set(), {}
    for offset in range(0, len(uf2), 512):
        block = uf2[offset:offset + 512]
        magic_a, magic_b, flags, target, size, number, count, family = struct.unpack_from("<IIIIIIII", block)
        if (magic_a, magic_b, struct.unpack_from("<I", block, 508)[0]) != (
                0x0A324655, 0x9E5D5157, 0x0AB16F30):
            raise ValueError("UF2 magic mismatch")
        if not flags & 0x2000 or family != 0xE48BFF56 or size != 256:
            raise ValueError("UF2 is not an RP2040 flash image")
        if count != len(uf2) // 512 or not 0x10000000 <= target < target + size <= 0x101FE000:
            raise ValueError("UF2 block count or flash address is invalid")
        if target in targets or number in blocks:
            raise ValueError("Duplicate UF2 destination or block")
        targets.add(target)
        blocks.add(number)
        programmed.update((target + index, byte) for index, byte in enumerate(block[32:288]))
    if blocks != set(range(len(uf2) // 512)):
        raise ValueError("UF2 sequence is incomplete")
    for segment in flash_segments:
        content = elf[segment["file_offset"]:segment["file_offset"] + segment["file_size"]]
        if any(programmed.get(segment["lma"] + index) != byte for index, byte in enumerate(content)):
            raise ValueError("UF2 bytes do not match the linked ELF")
    servo_profile = None
    if "servo_pulse_profile" in symbols:
        symbol = symbols["servo_pulse_profile"]
        if symbol["size"] != 14:
            raise ValueError("Unexpected linked servo profile size")
        segment = next((s for s in segments if s["vma"] <= symbol["address"] and
                        symbol["address"] + 14 <= s["vma"] + s["file_size"]), None)
        if segment is None:
            raise ValueError("Linked servo profile has no initialized ELF bytes")
        offset = segment["file_offset"] + symbol["address"] - segment["vma"]
        values = struct.unpack_from("<7H", elf, offset)
        expected = {0:(0,0,1000,1000,180,500,2500), 1:(1,80,1444,1000,90,750,2150),
                    2:(2,0,1000,1000,180,1111,1777)}
        if values != expected.get(values[0]):
            raise ValueError("Linked servo profile disagrees with the reviewed pulse bounds")
        servo_profile = dict(zip(("profile_id","origin_angle_deg","origin_pulse_us","span_us",
                                  "span_deg","minimum_us","maximum_us"), values))
    stopped_settle_ms = None
    if "servo_stopped_settle_ms" in symbols:
        symbol = symbols["servo_stopped_settle_ms"]
        segment = next((s for s in segments if s["vma"] <= symbol["address"] and
                        symbol["address"] + 2 <= s["vma"] + s["file_size"]), None)
        if symbol["size"] != 2 or segment is None:
            raise ValueError("Unexpected stopped-servo settling descriptor")
        offset = segment["file_offset"] + symbol["address"] - segment["vma"]
        stopped_settle_ms = struct.unpack_from("<H", elf, offset)[0]
        if stopped_settle_ms not in (0, 1000):
            raise ValueError("Unreviewed stopped-servo settling delay")
    body_profile = None
    if "body_scan_profile" in symbols:
        symbol = symbols["body_scan_profile"]
        segment = next((s for s in segments if s["vma"] <= symbol["address"] and
                        symbol["address"] + symbol["size"] <= s["vma"] + s["file_size"]), None)
        if symbol["size"] not in (16,18) or segment is None:
            raise ValueError("Unexpected linked body-scan descriptor")
        offset = segment["file_offset"] + symbol["address"] - segment["vma"]
        values = struct.unpack_from("<8H", elf, offset)
        allowed = {(mode,span,50,40,pwm,145,120,6000)
                   for mode,span in ((1,100),(2,750)) for pwm in (25,35)}
        if values not in allowed:
            raise ValueError("Unreviewed body-scan motion bounds")
        body_profile = dict(zip(("mode","span_ddeg","step_ddeg","speed_dcms","pwm_percent","track_mm","limit_seconds","minimum_kp_milli"), values))
        body_profile["coupled_yaw_stop"] = struct.unpack_from("<H", elf, offset+16)[0] if symbol["size"]==18 else 0
        if body_profile["coupled_yaw_stop"] not in (0,1):
            raise ValueError("Unknown body-scan turn controller")
        for name in ("robot_body_scan_start_locked", "robot_body_scan_step_locked", "robot_body_scan_motion_permitted", "robot_body_scan_submit_locked", "robot_body_scan_perception"):
            if name not in symbols or not symbols[name]["size"]:
                raise ValueError(f"Missing body-scan subsystem: {name}")
    return dict(verified_utc=datetime.datetime.now(datetime.timezone.utc).isoformat(),
                target="RP2040 / Pico W", uf2_sha256=hashlib.sha256(uf2).hexdigest(),
                elf_sha256=hashlib.sha256(elf).hexdigest(), uf2_matches_elf=True,
                build_configuration=dict(SMP=1, CONSOLE="usb_cdc", WIFI="cyw43", WIFI_JOIN=1,
                                         WIFI_NETIF=1, WIFI_DHCP=1, WIFI_DNS=1, WIFI_UDP=0,
                                         WIFI_TCP=0, BUDDY1=1, EXE_FILE="robocar_full_system",
                                         note="BUDDY1 enables lwIP TCP/MQTT; WIFI_TCP=0 disables legacy echo client"),
                uf2_bytes=len(uf2), uf2_blocks=len(blocks), flash_image_bytes=flash_end-0x10000000,
                reserved_config_bytes=8192, static_main_ram_bytes=ram_total,
                main_ram_bytes=256*1024, remaining_main_ram_for_kernel_allocations_bytes=256*1024-ram_total,
                separate_core1_stack_sram_bytes=8192,
                ram_sections=ram_sections,
                flash_critical_functions={name: hex(symbols[name]["address"] & ~1)
                                          for name in ("park_in_sram", "flash_program_sector")},
                linked_subsystems=list(required),
                mqtt_manual_test_linked=any(name in symbols for name in
                    ("robot_manual_receive_checked", "robot_manual_receive_result")),
                line_follow_test_linked="robot_line_test_start_locked" in symbols,
                servo_pulse_profile=servo_profile,
                stopped_edge_focus_linked="obstacle_refinement_center" in symbols,
                body_scan_profile=body_profile,
                stopped_servo_settle_ms=stopped_settle_ms,
                limitation="Static allocation/link evidence only; not hardware stack high-water or timing measurements")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--elf", type=Path, default=Path("build_make/robocar_full_system.elf"))
    parser.add_argument("--uf2", type=Path, default=Path("build_make/robocar_full_system.uf2"))
    parser.add_argument("--output", type=Path, default=Path("validation/firmware_manifest.json"))
    parser.add_argument("--manual-test", action="store_true", help="Label the separate bench-only image")
    parser.add_argument("--line-follow-test", action="store_true", help="Label the separate local five-second line test")
    parser.add_argument("--servo-wide-trial", action="store_true", help="Require the bounded wide-angle servo trial in the linked image")
    parser.add_argument("--servo-restricted-trial", action="store_true", help="Require the restricted legacy-span servo rollback in the linked image")
    parser.add_argument("--edge-focus", action="store_true", help="Require the linked diagnostic edge-window selector")
    parser.add_argument("--body-scan", type=int, choices=(0,1,2), default=0, help="Require the linked body-scan profile (1 short verification, 2 wider scan)")
    parser.add_argument("--body-pwm-limit", type=int, choices=(25,35), default=25, help="Require the linked body motor PWM cap")
    parser.add_argument("--body-coupled-turn", action="store_true", help="Require the linked differential-yaw stop controller")
    parser.add_argument("--stopped-settle-ms", type=int, choices=(0,1000), help="Require the linked stopped-scan settling delay")
    args = parser.parse_args()
    result = inspect(args.elf, args.uf2)
    if (result["body_scan_profile"] or {}).get("mode", 0) != args.body_scan:
        raise ValueError("Requested body-scan label disagrees with the linked firmware")
    if args.body_scan and (args.manual_test or args.line_follow_test or not args.servo_restricted_trial):
        raise ValueError("Body scanning requires the restricted servo profile alone")
    result["build_configuration"]["BODY_SCAN"] = args.body_scan
    if args.body_scan and result["body_scan_profile"]["pwm_percent"] != args.body_pwm_limit:
        raise ValueError("Requested body PWM cap disagrees with the linked firmware")
    if not args.body_scan and args.body_pwm_limit != 25:
        raise ValueError("The floor motor-power trial requires a body-scan image")
    result["build_configuration"]["BODY_PWM_LIMIT"] = args.body_pwm_limit
    coupled=bool((result["body_scan_profile"] or {}).get("coupled_yaw_stop"))
    if coupled != args.body_coupled_turn:
        raise ValueError("Requested coupled-turn label disagrees with the linked firmware")
    result["build_configuration"]["BODY_COUPLED_TURN"] = int(coupled)
    if args.edge_focus and not result["stopped_edge_focus_linked"]:
        raise ValueError("The requested diagnostic edge-focus selector is not linked")
    result["build_configuration"]["STOPPED_EDGE_FOCUS"] = int(result["stopped_edge_focus_linked"])
    if result["mqtt_manual_test_linked"] != args.manual_test:
        raise ValueError("Requested manual-test label disagrees with linked firmware")
    if result["line_follow_test_linked"] != args.line_follow_test or (args.manual_test and args.line_follow_test):
        raise ValueError("Requested line-test label disagrees with linked firmware")
    result["build_configuration"]["MQTT_MANUAL_TEST"] = int(args.manual_test)
    result["build_configuration"]["LINE_FOLLOW_TEST"] = int(args.line_follow_test)
    servo_wide = bool(result["servo_pulse_profile"] and result["servo_pulse_profile"]["profile_id"] == 1)
    if servo_wide != args.servo_wide_trial:
        raise ValueError("Requested servo-wide-trial label disagrees with linked firmware")
    result["build_configuration"]["SERVO_WIDE_TRIAL"] = int(servo_wide)
    servo_restricted = bool(result["servo_pulse_profile"] and result["servo_pulse_profile"]["profile_id"] == 2)
    if servo_restricted != args.servo_restricted_trial or (args.servo_wide_trial and args.servo_restricted_trial):
        raise ValueError("Requested servo-restricted-trial label disagrees with linked firmware")
    result["build_configuration"]["SERVO_RESTRICTED_TRIAL"] = int(servo_restricted)
    if args.stopped_settle_ms is not None and result["stopped_servo_settle_ms"] != args.stopped_settle_ms:
        raise ValueError("Requested stopped-servo settling delay disagrees with linked firmware")
    tick_source = (Path(__file__).resolve().parents[1] / "config/config.h").read_text()
    tick_ms = int(re.search(r"#define\s+CNF_TIMER_PERIOD\s+(\d+)", tick_source).group(1))
    result["build_configuration"]["CNF_TIMER_PERIOD"] = tick_ms
    result["build_configuration"]["EXE_FILE"] = args.elf.stem
    result["motion_scope"] = "MQTT bench controls, local enable required" if args.manual_test else "Autonomous line following; obstacle coarse/fine/profiling then disarm; diagnostic MQTT only"
    if args.line_follow_test:
        result["motion_scope"] = "Local GP20 line test: one run/boot, <=5s, <=5cm/s targets, <=25% PWM; NO obstacle protection"
    if args.body_scan:
        result["motion_scope"] = f"Local GP20 body scan: one run/boot; centred restricted servo; encoder-based provisional yaw; <=4cm/s targets, <={args.body_pwm_limit}% PWM, <=120s; GP21 abort; no line following or remote start"
    root = Path(__file__).resolve().parents[1]
    protocol_source = (root / "app_program/robot_protocol.h").read_text(encoding="utf-8")
    result["protocol"] = {name: int(re.search(r"#define\s+"+macro+r"\s+(\d+)", protocol_source).group(1))
        for name, macro in (("wire_tag","ROBOT_WIRE_VERSION"),("full_meaningful_bits","ROBOT_FULL_BITS"),
                            ("full_bytes","ROBOT_FULL_BYTES"),("heartbeat_bytes","ROBOT_HEARTBEAT_BYTES"))}
    feature = re.search(r"#define\s+ROBOT_FEATURE_REVISION\s+(\d+)",protocol_source)
    result["protocol"]["feature_revision"] = int(feature.group(1)) if feature else 2
    sources = sorted(path for path in (root / "app_program").iterdir()
                     if path.suffix in (".c", ".h", ".def"))
    sources += [root / name for name in (
        "config/robot_hardware.h", "config/config.h", "build_make/pico_rp2040.mk",
        "etc/linker/pico_rp2040/tkernel_map.ld", "lib/libnet/lwip/include/lwipopts.h",
        "lib/libtm/sysdepend/pico_rp2040/usb/usb_tinyusb_glue.c",
        "lib/libwifi/sysdepend/pico_rp2040/cyw43_utk.c")]
    stale = [str(path.relative_to(root)) for path in sources
             if path.stat().st_mtime_ns > args.elf.stat().st_mtime_ns]
    if stale:
        raise ValueError("Source files are newer than ELF; rebuild first: " + ", ".join(stale))
    result["source_hash_encoding"] = "crlf_to_lf"
    result["application_and_integration_source_sha256"] = {
        path.relative_to(root).as_posix(): hashlib.sha256(path.read_bytes().replace(b"\r\n", b"\n")).hexdigest()
        for path in sources}
    result["python_protocol_sha256"] = hashlib.sha256((root / "robot_protocol.py").read_bytes().replace(b"\r\n", b"\n")).hexdigest()
    result["debug_protocol_sha256"] = hashlib.sha256((root / "debug_protocol.py").read_bytes().replace(b"\r\n", b"\n")).hexdigest()
    try:
        result["source_commit"] = subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=root, text=True).strip()
        result["source_branch"] = subprocess.check_output(["git", "branch", "--show-current"], cwd=root, text=True).strip()
        source_paths = [path.relative_to(root).as_posix() for path in sources]
        source_paths += ["robot_protocol.py", "debug_protocol.py"]
        result["includes_local_source_changes"] = bool(subprocess.check_output(
            ["git", "status", "--porcelain", "--", *source_paths], cwd=root, text=True).strip())
    except (OSError, subprocess.CalledProcessError):
        result["source_commit"] = "unavailable"
        result["includes_local_source_changes"] = True
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    print(f"UF2 verified: {result['uf2_blocks']} RP2040 blocks; {result['static_main_ram_bytes']} static main-RAM bytes")
    print(f"SHA256 {result['uf2_sha256']}")
