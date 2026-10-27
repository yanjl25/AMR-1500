import sys,unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from lift_idle_gate import IdleGate

class IdleGateTests(unittest.TestCase):
    def test_requires_continuous_stability_and_a_click(self):
        gate=IdleGate()
        self.assertFalse(gate.update(True,10))
        self.assertFalse(gate.accepts(dict(token=gate.token,action='start'),0,11))
        self.assertTrue(gate.update(True,12))
        self.assertFalse(gate.accepts(None,0,12))
        self.assertTrue(gate.accepts(dict(token=gate.token,action='start'),0,12))
    def test_old_click_is_invalid_after_loss_and_recovery(self):
        gate=IdleGate();gate.update(True,0);gate.update(True,2)
        old=dict(token=gate.token,action='start')
        self.assertFalse(gate.update(False,3))
        self.assertNotEqual(old['token'],gate.token)
        gate.update(True,4);self.assertTrue(gate.update(True,6))
        self.assertFalse(gate.accepts(old,0,6))
        self.assertTrue(gate.accepts(dict(token=gate.token,action='start'),0,6))
    def test_stale_or_future_click_cannot_start(self):
        gate=IdleGate();gate.update(True,0);gate.update(True,2)
        click=dict(token=gate.token,action='start')
        for age in (-.01,2,10):self.assertFalse(gate.accepts(click,age,2))
    def test_repeated_unhealthy_samples_do_not_accumulate_stability(self):
        gate=IdleGate()
        for now in range(10):self.assertFalse(gate.update(False,now))
        self.assertFalse(gate.update(True,10));self.assertFalse(gate.update(True,11.9))
        self.assertFalse(gate.update(False,12));self.assertFalse(gate.update(True,14))
        self.assertTrue(gate.update(True,16))

if __name__=='__main__':unittest.main()
