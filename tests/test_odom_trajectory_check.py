import math
import sys
import unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from odom_trajectory_check import check_increment
class TrajectoryCheckTest(unittest.TestCase):
    def poses(self,heading,l,r):
        b=dict(params=dict(wheel_radius=100,gear_den=100,gear_num=227,track_width=785),position=[100,200],x_um=1000,y_um=-2000,yaw_urad=int(heading*1e6),continuous=1,fault=0)
        e=dict(b);e['position']=[100-l,200+r]
        scale=100*100*6.283/(65536*227)
        d=(l+r)*scale/2;angle=(r-l)*scale/785
        h=angle/2;factor=math.sin(h)/h if h else 1
        e.update(x_um=b['x_um']+round(1000*d*factor*math.cos(heading+h)),y_um=b['y_um']+round(1000*d*factor*math.sin(heading+h)),yaw_urad=b['yaw_urad']+round(angle*1e6))
        return b,e
    def test_both_arcs_and_heading_translation(self):
        for case,h,l,r in [('arc_ccw',0,7000,16000),('arc_cw',0,16000,7000),('heading_forward',.3,11000,11000)]:
            b,e=self.poses(h,l,r)
            self.assertTrue(check_increment(b,e,case)['passed'])
    def test_body_axes_bug_and_invalid_pose_rejected(self):
        b,e=self.poses(.3,11000,11000);e['y_um']=b['y_um']
        self.assertFalse(check_increment(b,e,'heading_forward')['passed'])
        b,e=self.poses(0,7000,16000);e['continuous']=0
        self.assertFalse(check_increment(b,e,'arc_ccw')['passed'])
    def test_wrong_curvature_and_tiny_heading_rejected(self):
        b,e=self.poses(0,16000,7000)
        self.assertFalse(check_increment(b,e,'arc_ccw')['passed'])
        b,e=self.poses(0,11000,11000)
        self.assertFalse(check_increment(b,e,'heading_forward')['passed'])
if __name__=='__main__':unittest.main()
