import math
import sys
import unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from amr_ground_distance_test import speed_target,TestAbort


class PlanTest(unittest.TestCase):
    def test_reject_nonfinite_and_terminal_zero(self):
        for value in (math.nan,math.inf,-math.inf):
            with self.assertRaises(TestAbort):speed_target(value,0,0)
        for distance in (7.9,8,8.1):self.assertEqual(speed_target(distance,1,10),0)

    def test_lagged_plant_reaches_peak_then_stops(self):
        # Independent first-order plant at 10ms; commands held 100ms.
        # Checks experiment profile, not real stopping performance or ROS.
        for lag in (.02,.1,.2):
            x=v=command=peak=0.
            for n in range(4000):
                t=n*.01
                if n%10==0:command=speed_target(x,v,t)
                self.assertTrue(0<=command<=1)
                v+=(command-v)*min(.01/lag,1);x+=v*.01;peak=max(peak,v)
                if x>=7.85 and command==0 and v<.002:break
            else:self.fail('profile never stopped')
            self.assertGreater(peak,.98)
            self.assertTrue(7.85<=x<=8.15,(lag,x))


if __name__=='__main__':unittest.main()
