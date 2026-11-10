"""No SWD/network: exercise incremental evidence and failure retention."""
import json
from pathlib import Path
import sys
import tempfile
import unittest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from ota_finish_capture import capture, signals, EventTail


class Clock:
    now = 0
    def read(self): return self.now
    def sleep(self, delay): self.now += delay


class CaptureTests(unittest.TestCase):
    def row(self, tick=0, **values):
        return dict(tick_ms=tick, values=values, running=True)

    def test_clock_wrap_is_distinct_from_restart_and_emit_failure(self):
        self.assertEqual(signals(self.row(20),self.row(0xfffffff0)),[])
        self.assertIn('clock_restarted_or_inconsistent_read',signals(self.row(20),self.row(10000)))
        row=self.row(worker={'protocol':{'reply_trace':{'opcode':3,'phase':4,'emitted':0}}})
        self.assertIn('finish_emit_failed',signals(row,None))
        row['values']['worker']['protocol']['reply_trace']['emitted']=1
        self.assertEqual(signals(row,None),[])
        row=self.row(10000);row['tick_after_ms']=20
        self.assertIn('clock_restarted_during_nonatomic_sample',signals(row,None))
        row['running']=False
        self.assertIn('core_not_running_no_resume',signals(row,None))
        row=self.row(100,watchdog_unhealthy_count=1,rtos_fault={'kind':2},cpu_fault={'hfsr':1})
        found=signals(row,self.row(90,watchdog_unhealthy_count=0))
        self.assertIn('watchdog_unhealthy_count_increased',found)
        self.assertIn('rtos_fault_latched',found)
        self.assertIn('CPU_fault_latched',found)
        self.assertIn('watchdog_first_late_frozen',signals(self.row(100,watchdog_first_late={'valid':True}),None))
        self.assertNotIn('watchdog_first_late_frozen',signals(self.row(100,watchdog_first_late={'valid':False}),None))
        self.assertIn('tcp_safety_gate_first_rejection',signals(self.row(first_gate_rejection={'valid':1}),None))
        self.assertNotIn('tcp_safety_gate_first_rejection',signals(self.row(first_gate_rejection={'valid':0}),None))

    def test_partial_control_record_waits_for_newline(self):
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/'events';tail=EventTail(p)
            self.assertEqual(tail.poll(),[])
            p.write_bytes(b'{"event":"command_failed"}')
            self.assertEqual(tail.poll(),[])
            with p.open('ab') as f:f.write(b'\n')
            self.assertEqual(tail.poll(),['control_event:command_failed'])
            self.assertEqual(tail.poll(),[])
            p.write_bytes(b'')
            with self.assertRaisesRegex(ValueError,'truncated'):tail.poll()

    def test_failure_records_persist_before_later_reader_error_no_retry(self):
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/'capture.jsonl';clock=Clock();calls=[]
            def reader():
                calls.append(1)
                if len(calls)==3:raise RuntimeError('probe lost')
                return self.row(len(calls))
            with self.assertRaisesRegex(RuntimeError,'probe lost'):
                capture(reader,p,5,1,clock=clock.read,sleep=clock.sleep)
            rows=[json.loads(x) for x in p.read_text().splitlines()]
            self.assertEqual(len([x for x in rows if x['event']=='sample']),2)
            self.assertEqual(rows[-2]['event'],'capture_error_no_reconnect')
            self.assertEqual(len(calls),3)
            self.assertEqual(json.loads(p.with_suffix('.first-event.json').read_text())['error'],'probe lost')
            with self.assertRaises(ValueError):capture(reader,p)
            self.assertEqual(len(calls),3)

    def test_control_failure_captures_same_iteration_then_bounded_tail(self):
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/'capture.jsonl';events=Path(d)/'events';clock=Clock();calls=[]
            def reader():
                calls.append(1)
                return self.row(len(calls))
            def sleep(delay):
                clock.sleep(delay)
                if clock.now==2:events.write_text('{"event":"command_failed"}\n')
            count=capture(reader,p,420,1,events,2,clock.read,sleep)
            self.assertEqual(count,5)
            first=json.loads(p.with_suffix('.first-event.json').read_text())
            self.assertEqual(first['tick_ms'],3)
            self.assertIn('control_event:command_failed',first['signals'])

    def test_RAM_fault_does_not_end_before_later_client_timeout(self):
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/'capture.jsonl';clock=Clock()
            count=capture(lambda:self.row(int(clock.now),maintenance={'first_fault':{'valid':1}}),
                          p,5,1,tail_seconds=1,clock=clock.read,sleep=clock.sleep)
            self.assertEqual(count,5)
            first=json.loads(p.with_suffix('.first-event.json').read_text())
            self.assertIn('maintenance_first_fault',first['signals'])


if __name__=='__main__':unittest.main()
