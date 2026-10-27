"""Cross-language schema/golden vectors and exhaustive compact diagnostic inputs."""
import random
import re
import sys
from pathlib import Path
root=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(root))
import robot_protocol as p
fields=[(name,int(bits)) for name,bits in re.findall(r'ROBOT_FIELD\((\w+),\s*(\d+)\)',(root/'app_program/robot_wire_fields.def').read_text())]
assert fields==list(p.FULL_FIELDS)
packet=bytes.fromhex((root/'tests/full_protocol_golden.hex').read_text())
s=p.decode_telemetry(packet)
assert s['source']=='pico' and s['session_id']==0x12345678 and s['sequence']==0x3210
assert s['left_distance_mm']==-123456 and s['right_distance_mm']==123456
assert s['pitch_deg']==-12.34 and s['motion_event']==7 and s['height_valid']==1 and s['height_source']==1
assert s['range_age_ms']==40 and s['profile_age_ms']==60 and s['line_age_ms']==20 and s['motion_age_ms']==40
assert s['scan_distances_cm']==[0,1,4,12,33,70,100,200,250,300,350,399,400]
assert p.encode_telemetry(s)==packet
assert len(packet)==105 and s['start_blockers']==0x607 and s['manual_test_enabled']==0
assert p.decode_command(p.encode_command('REQUEST_SCAN'))=={'command':'REQUEST_SCAN'}
legacy=bytearray(packet[:102]);legacy[0]=(legacy[0]&~3)|2
old=p.decode_telemetry(bytes(legacy))
assert old['version']==2 and 'manual_test_enabled' not in old
bad=p._pack(p.FULL_FIELDS,dict(p._unpack(p.FULL_FIELDS,packet),scan_valid_rays=14))
try: p.decode_telemetry(bad)
except ValueError: pass
else: raise AssertionError('Reserved ray count accepted')
for value in range(65536):
    payload=value.to_bytes(2,'little')
    valid=(value&3==1 and value>>2<=9900) or (value&3==2 and value>>11==0 and (value>>2)&63<39 and (value>>8)&7<7)
    try: p.decode_command(payload)
    except ValueError: assert not valid
    else: assert valid
for period in range(100,10001):
    assert p.decode_command(p.encode_command('SET_TELEMETRY_RATE',period))['value_ms']==period
for forbidden in ('STOP','START','RUN','STRAIGHT','LEFT','RIGHT','UTURN_L','UTURN_R'):
    try: p.encode_command(forbidden)
    except ValueError: pass
    else: raise AssertionError('Remote motion opcode accepted')
rng=random.Random(16)
for _ in range(1000):
    d=dict(source='simulator',session_id=rng.randrange(1<<32),sequence=rng.randrange(1<<16),
        uptime_ms=rng.randrange(1<<32),left_speed=rng.randrange(-1000,1001)/10,
        right_speed=rng.randrange(-1000,1001)/10,left_distance_mm=rng.randrange(-(1<<31),1<<31),
        right_distance_mm=rng.randrange(-(1<<31),1<<31),pitch_deg=rng.randrange(-9000,9001)/100,
        roll_deg=rng.randrange(-18000,18001)/100,heading_deg=rng.randrange(36000)/100,
        scan_distances_cm=[rng.randrange(401) for _ in range(13)])
    decoded=p.decode_telemetry(p.encode_telemetry(d))
    for name in ('session_id','sequence','uptime_ms','left_speed','right_speed','left_distance_mm','right_distance_mm','pitch_deg','roll_deg','heading_deg','scan_distances_cm'):
        assert decoded[name]==d[name],name
for bad in (b'',packet[:-1],packet+b'\x00',bytes([packet[0]&~3])+packet[1:]):
    try: p.decode_telemetry(bad)
    except ValueError: pass
    else: raise AssertionError('Invalid length/padding accepted')
for source in ('pico','simulator'):
    for status in ('online','offline'):
        hb=p.decode_heartbeat(p.encode_heartbeat(0xffffffff,65535,0xffffffff,status,source))
        assert hb==dict(session_id=0xffffffff,sequence=65535,uptime_ms=0xffffffff,source=source,status=status)
bad_heartbeat=bytearray(p.encode_heartbeat(1,2,3));bad_heartbeat[-1]|=128
try: p.decode_heartbeat(bad_heartbeat)
except ValueError: pass
else: raise AssertionError('Invalid heartbeat padding accepted')
print('Full protocol: shared schema, C golden, 65536 command words, 1000 round trips, freshness and source labels passed.')
