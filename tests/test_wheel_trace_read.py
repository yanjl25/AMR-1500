import struct
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from wheel_trace_read import decode

header = [0x57485452,1,96,128,4,96,2,1,1000,502000]
blob = bytearray(struct.pack('<10I',*header) + bytes(96*128))
for index in range(96):
    struct.pack_into('<I',blob,40+index*128,index)
struct.pack_into('<I',blob,40+3*128+28*4,0xfffffff7)
result=decode(bytes(blob))
assert result['rows'][0]['now']==4 and result['rows'][-1]['now']==3
assert result['rows'][-1]['right_mm_s']==-9
for slot,value in ((6,1),(4,96),(5,97),(3,64)):
    bad=bytearray(blob)
    struct.pack_into('<I',bad,slot*4,value)
    try:
        decode(bytes(bad))
    except ValueError:
        continue
    raise AssertionError((slot,value))
try:
    decode(bytes(blob[:-1]))
except ValueError:
    pass
else:
    raise AssertionError('truncated trace accepted')
print('PASS: ring ordering, signed velocity, unfrozen/bad-index/bad-size/truncated rejection')
header2 = [0x57485452,2,96,164,1,1,2,1,1000,2000]
blob2 = bytearray(struct.pack('<10I',*header2) + bytes(96*164))
struct.pack_into('<I',blob2,40+32*4,0xffffe0c0) # left position -8000
struct.pack_into('<I',blob2,40+34*4,0xfffd085b) # negative last admitted target
parsed2=decode(bytes(blob2))
assert parsed2['rows'][0]['left_position']==-8000
assert parsed2['rows'][0]['submitted_left']<0
assert len(parsed2['rows'])==1 and parsed2['header']['version']==2
print('PASS: version 2 encoder/target decode and version 1 compatibility')
from wheel_trace_analyze import delta32, analyze
assert delta32(-2147483648,2147483647)==1
assert delta32(2147483647,-2147483648)==-1
sample=parsed2['rows'][0]
sample.update(now=1000,left_tpdo_at=1000,right_tpdo_at=1000,source_flags=5,
              left_position=100,right_position=100)
later=dict(sample)
later.update(now=2000,left_tpdo_at=2000,right_tpdo_at=2000,
             left_position=102,right_position=98,left_tpdo_raw=1,right_tpdo_raw=-1)
result=analyze(dict(header={'version':2},rows=[sample,sample,later,later]))
assert len(result['events'])==4 and len(result['reverse_position_events'])==2
assert all(e['negative_velocity_with_reverse_position'] for e in result['reverse_position_events'])
print('PASS: encoder timer dedup, signed position wrap and physical left/right directions')
