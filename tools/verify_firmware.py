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
                mqtt_manual_test_linked="robot_manual_receive_result" in symbols,
                line_follow_test_linked="robot_line_test_start_locked" in symbols,
                limitation="Static allocation/link evidence only; not hardware stack high-water or timing measurements")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--elf", type=Path, default=Path("build_make/robocar_full_system.elf"))
    parser.add_argument("--uf2", type=Path, default=Path("build_make/robocar_full_system.uf2"))
    parser.add_argument("--output", type=Path, default=Path("validation/firmware_manifest.json"))
    parser.add_argument("--manual-test", action="store_true", help="Label the separate bench-only image")
    parser.add_argument("--line-follow-test", action="store_true", help="Label the separate local five-second line test")
    args = parser.parse_args()
    result = inspect(args.elf, args.uf2)
    if result["mqtt_manual_test_linked"] != args.manual_test:
        raise ValueError("Requested manual-test label disagrees with linked firmware")
    if result["line_follow_test_linked"] != args.line_follow_test or (args.manual_test and args.line_follow_test):
        raise ValueError("Requested line-test label disagrees with linked firmware")
    result["build_configuration"]["MQTT_MANUAL_TEST"] = int(args.manual_test)
    result["build_configuration"]["LINE_FOLLOW_TEST"] = int(args.line_follow_test)
    tick_source = (Path(__file__).resolve().parents[1] / "config/config.h").read_text()
    tick_ms = int(re.search(r"#define\s+CNF_TIMER_PERIOD\s+(\d+)", tick_source).group(1))
    result["build_configuration"]["CNF_TIMER_PERIOD"] = tick_ms
    result["build_configuration"]["EXE_FILE"] = args.elf.stem
    result["motion_scope"] = "MQTT bench controls, local enable required" if args.manual_test else "Autonomous line following; obstacle coarse/fine/profiling then disarm; diagnostic MQTT only"
    if args.line_follow_test:
        result["motion_scope"] = "Local GP20 line test: one run/boot, <=5s, <=5cm/s targets, <=25% PWM; NO obstacle protection"
    root = Path(__file__).resolve().parents[1]
    protocol_source = (root / "app_program/robot_protocol.h").read_text(encoding="utf-8")
    result["protocol"] = {name: int(re.search(r"#define\s+"+macro+r"\s+(\d+)", protocol_source).group(1))
        for name, macro in (("wire_tag","ROBOT_WIRE_VERSION"),("full_meaningful_bits","ROBOT_FULL_BITS"),
                            ("full_bytes","ROBOT_FULL_BYTES"),("heartbeat_bytes","ROBOT_HEARTBEAT_BYTES"))}
    result["protocol"]["feature_revision"] = 2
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
