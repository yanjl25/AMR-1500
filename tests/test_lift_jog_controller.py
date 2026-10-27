import struct,sys,unittest,json,tempfile
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from lift_jog_controller import write_request,publish_gate,snapshot_home,decode_hold_ring
from lift_jog_state_observer import publish_state
from unittest.mock import patch
class FakeTarget:
    def __init__(self):self.writes=[]
    def write32(self,address,value):self.writes.append((address,struct.pack('<I',value)))
    def write_memory_block8(self,address,values):self.writes.append((address,bytes(values)))
class MailboxWrites(unittest.TestCase):
    def test_hold_ring_wrap_order_and_signed_velocity(self):
        rows=[struct.pack('<IIIiiiII',i,i-1 if i else 0,i,123,-22848,0,771,1695) for i in range(96)]
        raw=b''.join(rows);result=decode_hold_ring(raw,2,4)
        self.assertEqual([r['now_us'] for r in result],[94,95,0,1])
        self.assertTrue(all(r['velocity']==-22848 for r in result))
        self.assertEqual(decode_hold_ring(raw,0,0),[])
        with self.assertRaises(AssertionError):decode_hold_ring(raw,96,1)
    def test_home_probe_signed_edge_positions(self):
        class ReadTarget:
            def read32(self,address):return 2
            def read_memory_block8(self,address,count):
                return list(struct.pack('<5I4i',2,4,1,1,1,-19,-11,-13,-10))
        row=snapshot_home(ReadTarget(),dict(address=0x20001000,size=36))
        self.assertEqual(row['stage'],4)
        self.assertEqual((row['stage_position'],row['first_edge'],row['exit_edge'],row['fine_edge']),(-19,-11,-13,-10))
    def test_extended_repeat_probe_keeps_counter_unsigned(self):
        class ReadTarget:
            def read32(self,address):return 2
            def read_memory_block8(self,address,count):
                return list(struct.pack('<5I4i2I3i',2,4,1,1,1,-19,-11,-13,-10,1,3,-11,-10,-9))
        row=snapshot_home(ReadTarget(),dict(address=0x20001000,size=56))
        self.assertEqual(row['cycle_count'],3)
        self.assertEqual([row[k] for k in ['fine_edge_1','fine_edge_2','fine_edge_3']],[-11,-10,-9])
    def test_state_publish_retries_transient_rename_and_fails_persistent_lock(self):
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/'latest.json';original=Path.replace;calls=[]
            def transient(source,dest):
                calls.append(1)
                if len(calls)<3:raise PermissionError('simulated reader')
                return original(source,dest)
            with patch.object(Path,'replace',transient):publish_state(path,dict(at=123,states={}))
            self.assertEqual(len(calls),3)
            self.assertEqual(json.loads(path.read_text())['at'],123)
            with patch.object(Path,'replace',side_effect=PermissionError('persistent reader')) as replace:
                with self.assertRaises(PermissionError):publish_state(path,dict(at=124,states={}))
                self.assertEqual(replace.call_count,11)
            self.assertEqual(json.loads(path.read_text())['at'],123)
    @unittest.skipUnless(sys.platform=='win32','Windows file-sharing regression')
    def test_gate_update_with_reader_preventing_rename(self):
        import ctypes
        kernel=ctypes.WinDLL('kernel32',use_last_error=True)
        kernel.CreateFileW.restype=ctypes.c_void_p
        kernel.CreateFileW.argtypes=[ctypes.c_wchar_p,ctypes.c_uint32,ctypes.c_uint32,ctypes.c_void_p,ctypes.c_uint32,ctypes.c_uint32,ctypes.c_void_p]
        kernel.CloseHandle.argtypes=[ctypes.c_void_p]
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/'ready.json';publish_gate(path,dict(state='failed',token='fixed'))
            handle=kernel.CreateFileW(str(path),0x80000000,3,None,3,0,None)
            self.assertNotEqual(handle,ctypes.c_void_p(-1).value)
            try:
                for i in range(50):publish_gate(path,dict(state='ready',token='fixed',index=i))
                self.assertEqual(json.loads(path.read_text())['index'],49)
            finally:kernel.CloseHandle(handle)
    def test_commit_last_and_only_declared_mailbox(self):
        target=FakeTarget();box=dict(address=0x20001000,size=16)
        write_request(target,box,9,17,1,200000)
        self.assertEqual(target.writes,[(0x20001000,b'\0'*4),
            (0x20001004,struct.pack('<III',17,1,200000)),(0x20001000,struct.pack('<I',9))])
        self.assertTrue(all(0x20001000<=address and address+len(data)<=0x20001010 for address,data in target.writes))
    def test_wrong_range_size_or_operation_never_writes(self):
        for address,size,op in [(0x40000000,16,1),(0x20001000,20,1),(0x20001000,16,99)]:
            target=FakeTarget()
            with self.assertRaises(AssertionError):write_request(target,dict(address=address,size=size),1,17,op,10)
            self.assertFalse(target.writes)
if __name__=='__main__':unittest.main()
