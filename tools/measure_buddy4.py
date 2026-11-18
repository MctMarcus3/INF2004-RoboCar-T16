#!/usr/bin/env python3
"""Measure Buddy 4 record storage without editing source or shared evidence.

Default: ARM GCC Cortex-M0+ ABI. --host gives host-only sizes for software review.
The before_compliance reference reconstructs only the timer/latch header changes.
The scalar_reference removes bit widths; it is not historical whole-firmware RAM.
Print JSON to stdout; redirect into build_make if a saved measurement is needed.
"""
import argparse
import hashlib
import json
import re
import shutil
import subprocess
import tempfile
from pathlib import Path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--compiler")
    parser.add_argument("--host", action="store_true")
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[1]
    app = root / "app_program"
    compiler = args.compiler or shutil.which("cc" if args.host else "arm-none-eabi-gcc")
    if not compiler:
        parser.error("ARM compiler unavailable; pass --compiler /path/to/arm-none-eabi-gcc")
    flags = ["-std=gnu11", "-ffreestanding"]
    if not args.host:
        flags += ["-mcpu=cortex-m0plus", "-mthumb", "-mfloat-abi=soft",
                  "-D_PICO_RP2040_", "-DCNF_SMP=1", "-DBUDDY1=1"]
    includes = [root / "tests/stubs"] if args.host else [
        root / "include", root / "config", root / "kernel/knlinc"]
    records = ["imu_sample_t", "imu_monitor_config_t", "imu_accel_calibration_t",
               "imu_monitor_t", "buddy4_snapshot_t", "buddy4_report_t", "buddy4_t",
               "hump_result_t", "hump_height_t", "imu_odometry_t"]
    headers = {p.name: p.read_text() for p in app.glob("*.h")}
    if not re.search(r"unsigned int hump_elapsed_us\s*:\s*26\s*;", headers["imu_monitor.h"]):
        parser.error("Expected the reviewed 26-bit timer; update the comparison if its contract changes")
    if not re.search(r"unsigned int fault_latched\s*:\s*1\s*;", headers["buddy4_data.h"]):
        parser.error("Expected the reviewed one-bit local fault latch")
    probe = '#include "buddy4_utk.h"\n#include "buddy4_data.h"\n'
    probe += ''.join(f'unsigned char b4_size_{name}[sizeof({name})];\n' for name in records)
    sizes = {}
    with tempfile.TemporaryDirectory(prefix="buddy4-representation-") as tmp:
        workspace = Path(tmp)
        for profile in ("before_compliance", "current", "scalar_reference"):
            folder = workspace / profile
            folder.mkdir()
            for name, original in headers.items():
                text = original
                if profile == "before_compliance":
                    if name == "imu_monitor.h":
                        text = re.sub(r"unsigned int hump_elapsed_us\s*:\s*26\s*;",
                                      "uint32_t hump_elapsed_us;", text, count=1)
                    if name == "buddy4_data.h":
                        text = re.sub(r"unsigned int fault_latched\s*:\s*1\s*;", "", text, count=1)
                elif profile == "scalar_reference":
                    text = re.sub(r":\s*\d+(?=\s*;)", "", text)
                (folder / name).write_text(text)
            source, assembly = folder / "measure.c", folder / "measure.s"
            source.write_text(probe)
            subprocess.run([compiler, *flags, "-I" + str(folder),
                            *["-I" + str(p) for p in includes],
                            "-S", str(source), "-o", str(assembly)], check=True)
            found = re.findall(r"\.size\s+b4_size_(\w+),\s*(\d+)", assembly.read_text())
            sizes[profile] = {name: int(size) for name, size in found}
            if set(sizes[profile]) != set(records):
                raise RuntimeError("Could not parse all compiler sizes; use a GCC-compatible assembler output")
    wire = (app / "robot_protocol.h").read_text()
    full = int(re.search(r"#define ROBOT_FULL_BYTES\s+(\d+)U", wire).group(1))
    meaningful = int(re.search(r"#define ROBOT_FULL_BITS\s+(\d+)U", wire).group(1))
    result = {
        "scope": "host ABI only" if args.host else "ARM Cortex-M0+ record ABI",
        "compiler": subprocess.check_output([compiler, "--version"], text=True).splitlines()[0],
        "records": [{"name": n, "before_compliance_bytes": sizes["before_compliance"][n],
                     "current_bytes": sizes["current"][n],
                     "scalar_reference_bytes": sizes["scalar_reference"][n]} for n in records],
        "changed_fields": {"hump_elapsed_us": {"bits": 26, "stored_range_us": [0, 65534999]},
                           "fault_latched": {"bits": 1, "range": [0, 1]},
                           "failed_reads": {"bits": 4, "range": [0, 10]}},
        "full_binary_payload": {"bytes": full, "meaningful_bits": meaningful,
                                "padding_bits": 8 * full - meaningful},
        "source_sha256": {name: hashlib.sha256(headers[name].encode()).hexdigest()
                          for name in ("imu_monitor.h", "buddy4_data.h", "buddy4_utk.h")},
        "limits": "Per-record comparison only; do not sum nested records. Not linked firmware RAM, "
                  "stack high-water, measured execution time or physical accuracy. Wire schema unchanged."
    }
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
