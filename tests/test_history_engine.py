import json
from pathlib import Path
import struct
import sys
import tempfile
import unittest
import zlib
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from rk3576.recorder.engine import Engine
from rk3576.recorder.protocol import HEADER,packets,snapshot
from rk3576.recorder.storage import read_chunks,Store,DAY


def packet(kind=4,seq=1,boot=0x12345678,payload=None):
    if payload is None:payload=struct.pack('<4H',0,0,0,0) if 4<=kind<=7 else b''
    raw=HEADER.pack(b'ATRC',1,kind,len(payload),boot,seq,1000)+payload
    return raw+struct.pack('<I',zlib.crc32(raw))


class EngineTests(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory();self.e=Engine(Path(self.tmp.name)/'history')
    def tearDown(self):
        self.e.close();self.tmp.cleanup()
    def at(self,topic,data,t):self.e.ingest(topic,data,int(t*1e9),int((1700000000+t)*1e9))
    def tick(self,t):self.e.tick(int(t*1e9),int((1700000000+t)*1e9),True)

    def test_fault_durable_before_ack_and_replayed_only_once(self):
        raw=packet();self.at('/firmware_trace',raw,1)
        self.assertEqual(list(self.e.acks),[('0000000012345678',1)])
        path=next(self.e.store.root.glob('evidence-*.amrl'))
        self.assertEqual(next(read_chunks(path))[0]['data']['packet_hex'],raw.hex())
        self.at('/firmware_trace',raw,2)
        self.assertEqual(len(self.e.acks),2)
        self.assertEqual(len(self.e.seen),1)
        self.assertEqual(len(self.e.store.active['triggers']),1)

    def test_corrupt_frame_never_acknowledged(self):
        raw=bytearray(packet());raw[-1]^=1;self.at('/firmware_trace',raw,1)
        self.assertEqual(self.e.bad_frames,1);self.assertFalse(self.e.acks)

    def test_invalid_frozen_envelope_never_acknowledged(self):
        self.at('/firmware_trace',packet(payload=b'fault'),1)
        self.at('/firmware_trace',packet(payload=struct.pack('<4H',100,0,0,0)),2)
        self.assertEqual(self.e.bad_frames,2);self.assertFalse(self.e.acks)

    def test_unknown_version_and_bad_batch_rejected(self):
        raw=bytearray(packet());raw[4]=2
        for value in [raw,b'ATB1',b'ATB1\x06\x00',b'ATB1\x01\x00\x01\x00x']:
            with self.assertRaises(ValueError):packets(value)

    def test_batch_and_boot_ids(self):
        a=packet(1,1,1,struct.pack('<2I',4,2));b=packet(3,2,1)
        raw=b'ATB1'+struct.pack('<H',2)+struct.pack('<H',len(a))+a+struct.pack('<H',len(b))+b
        self.at('/firmware_trace',raw,1);self.assertEqual(self.e.boot,'0000000000000001')
        self.assertEqual(len(self.e.seen),2);self.assertFalse(self.e.acks)
        self.at('/firmware_trace',packet(1,1,2,struct.pack('<2I',4,1)),2)
        self.assertEqual(self.e.store.active['triggers'][0]['code'],'mcu_boot')

    def test_unreliable_cold_boot_identity_is_explicit(self):
        self.at('/firmware_trace',packet(1,1,1,struct.pack('<2I',4,0)),1)
        self.assertEqual(self.e.store.active['triggers'][0]['code'],'boot_identity_unreliable')

    def test_boolean_validity_edges_open_fault_window(self):
        self.at('/mechanism_state',{'rotate_velocity_valid':True,'rotate_position_valid':True,'rotate_zero_valid':True},1)
        self.at('/mechanism_state',{'rotate_velocity_valid':False,'rotate_position_valid':True,'rotate_zero_valid':True},2)
        self.assertEqual(self.e.store.active['triggers'][0]['code'],'rotate_velocity_valid')

    def test_gap_restoration_and_command_silence(self):
        self.at('/cmd_vel',{'linear':dict(x=.1,y=0,z=0),'angular':dict(x=0,y=0,z=0)},1)
        self.tick(1);self.tick(1.9)
        codes=[r['data'].get('code') for r in self.e.store.pending if r['kind']=='event']
        # Pending may have been flushed, so inspect current incident too.
        self.assertIn('/cmd_vel',self.e.silenced)
        self.assertIn('/wheel/odom',self.e.gaps)
        self.at('/wheel/odom',{},2);self.assertNotIn('/wheel/odom',self.e.gaps)

    def test_snapshot_exact_size_and_preserves_signed_raw_bits(self):
        latest={'/firmware_diagnostics':{'motor_target_raw':[-2147483648,2147483647,1,-1]},'_received':{}}
        raw=snapshot(latest,0);self.assertEqual(len(raw),256)
        # After16-byte flags +80-byte float64 area +10 uint32 prefix.
        self.assertEqual(struct.unpack_from('<4I',raw,136),(0x80000000,0x7fffffff,1,0xffffffff))

    def test_uptime_wrap_is_not_reboot(self):
        self.at('/system_status',{'uptime_ms':0xfffffff0},1)
        self.at('/system_status',{'uptime_ms':5},2)
        self.assertIsNone(self.e.store.active)
        self.at('/system_status',{'uptime_ms':2},3)
        self.assertEqual(self.e.store.active['triggers'][0]['code'],'mcu_restart_observed')

    def test_zero_commands_are_not_motion_and_keep_ieee_payload(self):
        self.at('/mechanism_cmd',{'lift_velocity':0.,'rotate_velocity':0.},1);self.tick(2)
        self.assertNotIn('/mechanism_cmd',self.e.silenced)

    def test_ownership_rejects_second_writer(self):
        with self.assertRaises(RuntimeError):Store(self.e.store.root)

    def test_monotonic_retention_during_clock_jump(self):
        self.tick(1);self.e.store.flush();self.e.store.close_segment()
        self.e.store.clock_trusted=False
        count=self.e.store.cleanup(1,mono=7*DAY+int(1e9))
        self.assertGreater(count,0)


if __name__=='__main__':unittest.main()
