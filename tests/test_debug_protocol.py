"""Diagnostic bounds, exact schema sizes, cross-language golden and fixtures."""
import random
import subprocess
import os
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import debug_protocol as p
raw=dict(angle_deg=90,phase=1,raw_cm=37,attempt=3)
golden=bytes.fromhex('d478563412fefff0ffffff660280562504')
assert p.encode_diagnostic(6,raw,session_id=0x12345678,sequence=65534,
                           uptime_ms=0xfffffff0,severity='WARNING',dropped=9)==golden
decoded=p.decode_diagnostic(golden)
assert decoded['session_id']==0x12345678 and decoded['sequence']==65534
assert decoded['fields']['raw_cm']==37 and decoded['subsystem']=='ultrasonic'
assert decoded['severity']=='WARNING' and decoded['dropped']==9
stop=p.encode_diagnostic(9,dict(opcode=3,operation=13,outcome=3,command_sequence=175),
                         session_id=1,sequence=2,uptime_ms=2000)
decoded=p.decode_diagnostic(stop)
assert decoded['event']=='robot_manual_safety_stop' and decoded['fields']['stop_uptime_ms']==1825
assert decoded['fields']['reason']=='No valid forward echo'
echo=p.encode_diagnostic(6,dict(raw,raw_cm=401),session_id=1,sequence=3,uptime_ms=2000)
assert p.decode_diagnostic(echo)['fields']['range_state']=='no_return'
rng=random.Random(16)
for kind,(_,_,schema) in p.SCHEMAS.items():
    for iteration in range(150):
        values={name:rng.randint(low,high) for name,bits,low,high in schema}
        if kind==3: values['barcode']=rng.choice([*range(39),63])
        if kind==13:
            values['packed_cm']=rng.choice((0,100,401))
            values['valid_samples']=3 if values['packed_cm']==100 else 0
            values['attempts']=5
        if kind==14:
            values['expected_rays']=5 if values['mode']==1 else 31
            values['span_ddeg']=100 if values['mode']==1 else 750
        if kind==15:
            for i, angle in enumerate(range(35, 146, 10)):
                if not values["mask"] & (1 << i): values[f"probe_{angle}"] = 0
        packet=p.encode_diagnostic(kind,values,sequence=rng.randrange(65536),uptime_ms=rng.randrange(1<<32))
        assert len(packet)==p.WIRE_BYTES[kind]<=p.MAX_BYTES
        result=p.decode_diagnostic(packet)
        if result['event']=='robot_manual_safety_stop':
            assert result['fields']['reason_code']==values['operation']-8
            assert result['fields']['stop_age_ms']==values['command_sequence']
        elif kind==6 and values['raw_cm']==401:
            assert result['fields']['range_state']=='no_return' and not result['fields']['valid']
        else:
            assert all(result['fields'][name]==value for name,value in values.items())
        for bad in (packet[:-1],packet+b'\0',bytes([0xd5])+packet[1:]):
            try:p.decode_diagnostic(bad)
            except ValueError:pass
            else:raise AssertionError('Malformed diagnostic accepted')
        if p.WIRE_BITS[kind]%8:
            bad=packet[:-1]+bytes([packet[-1]|128])
            try:p.decode_diagnostic(bad)
            except ValueError:pass
            else:raise AssertionError('Nonzero padding accepted')
        name,bits,low,high=schema[0]
        for invalid in (low-1,high+1):
            values[name]=invalid
            try:p.encode_diagnostic(kind,values)
            except ValueError:pass
            else:raise AssertionError('Invalid field encoded')
assert not p.is_diagnostic(bytes([0xd4])*105)
for bad in (b'',b'{}',bytes([0xd4])*14):
    try:p.decode_diagnostic(bad)
    except ValueError:pass
    else:raise AssertionError('Invalid header accepted')
print('Diagnostic protocol: fifteen exact records, 2250 round trips, C golden, range/padding/source routing rejection passed.')

# Decode actual C snapshot output, independently of the Python reference encoder.
exe=Path(__file__).with_name("test_robot_diagnostics.exe" if os.name=="nt" else "test_robot_diagnostics")
if not exe.exists(): raise AssertionError("Build test_robot_diagnostics before running codec checks")
capture=subprocess.check_output([str(exe),"--vectors"],text=True)
records=[p.decode_diagnostic(bytes.fromhex(line)) for line in capture.splitlines()]
bykind={row['kind']:row for row in records}
assert set(bykind)=={1,2,3,4,5,8,10,11,12,15}
assert all(row['session_id']==0x12345678 and row['uptime_ms']==1000 for row in records)
assert [row['sequence'] for row in records]==list(range(10))
f=bykind[2]['fields']
assert (f['left_target_dcms'],f['right_target_dcms'],f['left_pwm_percent'],f['right_pwm_percent'])==(-123,456,-20,25)
assert f['left_encoder_count']==0xfffffffc and f['right_encoder_count']==123456
f=bykind[4]['fields']
assert (f['pitch_cd'],f['roll_cd'],f['heading_cd'],f['turn_ddps'])==(-1234,567,35999,-7200)
assert (f['read_errors'],f['deadline_misses'],f['max_execution_us'],f['max_release_lateness_us'])==(11,12,1300,14)
assert f['age_ms']==2 and f['flags']==3 and f['current_height_mm']==-15
assert bykind[3]['fields']['age_ms']==5 and bykind[3]['fields']['barcode']==10
assert bykind[8]['fields']['acoustic_width_cm']==28 and bykind[8]['fields']['age_ms']==100
assert 'uncalibrated' in bykind[8]['fields']['width_reason']
probes = bykind[15]['fields']
assert (probes['profile_sequence'],probes['mask'],probes['probe_35'],probes['probe_145'])==(17,2049,52,401)
print('Actual C snapshot cross-language decode: ten sensor/system record kinds including same-profile edge probes passed.')

assert (bykind[11]['fields']['ax_mg'],bykind[11]['fields']['ay_mg'],bykind[11]['fields']['mz_mgauss'])==(-4096,4096,2088)


# Verify every actual C descriptor width/range against the desktop schema.
import re
source=(Path(__file__).resolve().parents[1]/"app_program/robot_diagnostics.c").read_text()
order=re.search(r"schemas\[\]\s*=\s*\{(.*?)\};",source,re.S).group(1)
arrays=re.findall(r"\b(\w+_fields)\b",order)
assert len(arrays)==len(p.SCHEMAS)
for kind,array in enumerate(arrays,1):
    body=re.search(r"DiagnosticField\s+"+array+r"\[\]\s*=\s*\{(.*?)\};",source,re.S).group(1)
    entries=re.findall(r"(?:F\(|\{)\s*(\d+)\s*,\s*(-?\d+)\s*,\s*(UINT32_MAX|\d+)\s*(?:\)|\})",body)
    actual=[(int(bits),int(low),0xffffffff if high=="UINT32_MAX" else int(high)) for bits,low,high in entries]
    assert actual==[(bits,low,high) for _,bits,low,high in p.SCHEMAS[kind][2]],array
print('All C diagnostic descriptor widths/ranges match the desktop schema.')
