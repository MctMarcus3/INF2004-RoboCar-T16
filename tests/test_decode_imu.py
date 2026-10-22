import importlib.util
from pathlib import Path
spec=importlib.util.spec_from_file_location('decoder',Path(__file__).parents[1]/'tools/decode_imu.py')
m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
a=m.decode(bytes([1,120,131,0,0x12,0x34,0,0]))
assert a['valid'] and a['pitch_deg']==0 and a['hump']=='idle' and a['sequence']==0x1234
for code in range(256):
 a=m.decode(bytes([1,code,131,0,0,1,0,0]))
 assert a['valid']==((code>>2)<=60 and (code&3)<=2)
assert m.decode(bytes([1,255,134,4,0,1,0,101]))['pitch_deg'] is None
for data in [b'',b'\x01'*7,b'\x01'*9,b'\x02'*8,bytes([1,120,131,128,0,1,0,0])]:
 try: m.decode(data)
 except ValueError: pass
 else: raise AssertionError('malformed frame accepted')
print('PC decoder: all byte codes and malformed frame rejection passed.')
