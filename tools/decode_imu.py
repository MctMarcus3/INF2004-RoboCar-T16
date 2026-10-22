#!/usr/bin/env python3
"""Decode candidate Buddy 4 v1 frames; no dependencies for --hex.
Live: pip install paho-mqtt; python tools/decode_imu.py --broker HOST
This is a separate robocar/imu topic, not the final whole-robot layout.
"""
import argparse
import json

def decode(data):
    if len(data) != 8 or data[0] != 1:
        raise ValueError('expected eight bytes with version 1')
    if data[3] & ~0x1f:
        raise ValueError('reserved system fault bits must be zero')
    code, hump = data[1] >> 2, data[1] & 3
    flags = data[2]
    valid = bool(flags & 1) and not bool(flags & 4) and code <= 60 and hump <= 2
    return dict(version=1, valid=valid,
                pitch_deg=code * 3 - 90 if valid else None,
                hump=('idle', 'climbing', 'descending')[hump] if valid else 'unavailable',
                pitch_code=code, flags=flags, system_fault_mask=data[3],
                imu_fault=bool(data[3] & 4), sequence=int.from_bytes(data[4:6], 'big'),
                age_ms=None if data[6:8] == b'\xff\xff' else int.from_bytes(data[6:8], 'big'),
                height_experimental=bool(flags & 128))

def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--hex'); p.add_argument('--broker'); p.add_argument('--port',type=int,default=1883)
    a=p.parse_args()
    if a.hex:
        print(json.dumps(decode(bytes.fromhex(a.hex)),indent=2));return
    if not a.broker: p.error('provide --hex or --broker')
    import time
    import paho.mqtt.client as mqtt
    last=None
    def on_connect(c,userdata,flags,reason,properties): c.subscribe('robocar/imu')
    def on_message(c,userdata,msg):
        nonlocal last
        try:
            decoded=decode(msg.payload)
            if not msg.retain: last=time.monotonic()
            decoded['retained']=bool(msg.retain)
            print(json.dumps(decoded),flush=True)
        except ValueError as e: print('Rejected:',e,flush=True)
    c=mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
    c.on_connect=on_connect;c.on_message=on_message;c.connect(a.broker,a.port,60)
    c.loop_start()
    try:
        while True:
            time.sleep(1)
            if last is None or time.monotonic()-last>2:
                print('IMU communication stale/unknown (candidate PC timeout 2 s)',flush=True)
    except KeyboardInterrupt: pass
    finally: c.disconnect();c.loop_stop()
if __name__=='__main__': main()
