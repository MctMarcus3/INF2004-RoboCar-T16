#!/usr/bin/env python3
"""Prevent floating-point types/literals returning to application firmware.
Numerical reference tests and PC formatting may still use floating point.
The range/width contract and ABI measurements are in docs/MINIMUM_BITS.md.
"""
import re
from pathlib import Path
root=Path(__file__).resolve().parents[1]
pattern=re.compile(r"\b(?:float|double)\b|(?<![\w.])(?:\d+\.\d*|\.\d+|\d+[eE][+-]?\d+)(?:[eE][+-]?\d+)?[fFlL]?")
issues=[]
for path in sorted((root/"app_program").iterdir()):
    if path.suffix not in (".c",".h"): continue
    source=path.read_text(encoding="utf-8")
    source=re.sub(r'/\*.*?\*/|//[^\n]*|"(?:\\.|[^"\\])*"|\'(?:\\.|[^\'\\])*\'', " ",source,flags=re.S)
    if pattern.search(source): issues.append(str(path.relative_to(root)))
if issues: raise SystemExit("Floating-point application code: "+", ".join(issues))
print("Minimum-bit guard: no floating-point types or literals in application firmware.")
