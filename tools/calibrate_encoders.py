#!/usr/bin/env python3
"""Compute counts per metre from raw x4 counts and measured straight travel."""
import argparse

def delta32(end, start):
    value=(end-start)&0xffffffff
    return value if value<0x80000000 else value-0x100000000

def calibration(start,end,distance_cm):
    delta=delta32(end,start)
    if not delta or distance_cm<=0:
        raise ValueError("Need nonzero encoder change and positive travel distance")
    count=round(abs(delta)*100/distance_cm)
    if not 1<=count<=0xffffffff: raise ValueError("Counts/metre outside uint32 range")
    return count, 1 if delta>0 else -1

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    for side in ("left","right"):
        parser.add_argument(f"--{side}-start",type=int,required=True)
        parser.add_argument(f"--{side}-end",type=int,required=True)
    parser.add_argument("--distance-cm",type=float,default=100)
    args=parser.parse_args()
    for side in ("left","right"):
        count,polarity=calibration(getattr(args,f"{side}_start"),getattr(args,f"{side}_end"),args.distance_cm)
        print(f"ROBOT_ENCODER_{side.upper()}_COUNTS_PER_METRE = {count}U")
        if polarity<0:
            print(f"  Counts decreased while rolling forward: reverse ROBOT_ENCODER_{side.upper()}_POLARITY and verify again.")
    print("Enter the counts in config/robot_hardware.h, then rebuild and flash.")
if __name__=="__main__": main()
