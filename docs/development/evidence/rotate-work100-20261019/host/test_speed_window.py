import unittest
from speed_window import SpeedWindow
class SpeedTests(unittest.TestCase):
    def test_both_directions(self):
        for direction in (-1,1):
            s=SpeedWindow(1000)
            for i in range(1,5):s.observe(direction*i*5000,1000+i*50)
            self.assertEqual(s.qualify()['peak_deg_s'],100)
    def test_underspeed_is_not_top_speed(self):
        s=SpeedWindow(0)
        for i in range(1,6):s.observe(i*2500,i*50)
        with self.assertRaises(AssertionError):s.qualify()
    def test_isolated_peak_not_sustained(self):
        s=SpeedWindow(0);s.observe(10000,100);s.observe(10000,200)
        with self.assertRaises(AssertionError):s.qualify()
    def test_timestamp_wrap(self):
        s=SpeedWindow(0xffffffce);s.observe(5000,0);s.observe(10000,50);s.observe(15000,100)
        self.assertGreaterEqual(s.qualify()['fastest_continuous_seconds'],.15)
    def test_callback_burst_uses_producer_times(self):
        s=SpeedWindow(1000)
        for tick,travel in ((1100,10000),(1200,20000),(1300,30000)):s.observe(travel,tick)
        self.assertEqual(s.qualify()['peak_deg_s'],100)
    def test_duplicate_sample(self):
        s=SpeedWindow(0);s.observe(0,0);self.assertEqual(s.samples,0)
        with self.assertRaises(AssertionError):s.observe(1,0)
    def test_gap_and_future(self):
        for tick in (1700,900):
            with self.assertRaises(AssertionError):SpeedWindow(1000).observe(10000,tick)
if __name__=='__main__':unittest.main()
