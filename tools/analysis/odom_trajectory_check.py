"""架空圆弧/转向后直行的起止编码器对照；无硬件或ROS写入。"""

# Resolve both the grouped repository layout and flat exported tool bundles.
from pathlib import Path as _AMR_ToolPath
import sys as _AMR_tool_sys
_AMR_TOOLS_DIR = _AMR_ToolPath(__file__).resolve().parent
if (_AMR_TOOLS_DIR.parent / '_tool_entry.py').is_file():
    _AMR_TOOLS_DIR = _AMR_TOOLS_DIR.parent
if str(_AMR_TOOLS_DIR) not in _AMR_tool_sys.path:
    _AMR_tool_sys.path.insert(0, str(_AMR_TOOLS_DIR))

import argparse
import json
import math
from pathlib import Path
def difference(new,old):
    value=(new-old)&0xffffffff
    return value-(1<<32) if value>=1<<31 else value
def check_increment(before,after,case):
    p=before['params']
    scale=p['wheel_radius']*p['gear_den']*6.283/(65536*p['gear_num'])
    left=-difference(after['position'][0],before['position'][0])*scale
    right=difference(after['position'][1],before['position'][1])*scale
    distance=(left+right)/2
    angle=(right-left)/p['track_width']
    heading=before['yaw_urad']/1e6
    half=angle/2
    factor=math.sin(half)/half if half else 1
    ref_x=distance*factor*math.cos(heading+half)
    ref_y=distance*factor*math.sin(heading+half)
    dx=(after['x_um']-before['x_um'])/1000
    dy=(after['y_um']-before['y_um'])/1000
    yaw=(after['yaw_urad']-before['yaw_urad'])/1e6
    yaw=(yaw+math.pi)%(2*math.pi)-math.pi
    tolerance=.1 if case=='heading_forward' else .5
    checks=dict(parameters_unchanged=p==after['params'],continuous=bool(before['continuous'] and after['continuous']) and before['fault']==after['fault']==0,wheels_forward=left>20 and right>20,x_reference=abs(dx-ref_x)<=tolerance,y_reference=abs(dy-ref_y)<=tolerance,yaw_reference=abs(yaw-angle)<=.00002)
    if case=='heading_forward':
        checks.update(nonzero_start_heading=abs(heading)>=.15,world_y_changed=abs(dy)>5 and dy*math.sin(heading)>0)
    else:
        sign=1 if case=='arc_ccw' else -1
        checks.update(curvature_direction=angle*sign>.015,yaw_direction=yaw*sign>.015)
    return dict(passed=all(checks.values()),checks=checks,case=case,wheel_travel_mm=[left,right],start_heading_mrad=heading*1000,reference_delta=dict(x_mm=ref_x,y_mm=ref_y,yaw_mrad=angle*1000),actual_delta=dict(x_mm=dx,y_mm=dy,yaw_mrad=yaw*1000),tolerance_xy_mm=tolerance,note='端点等效圆弧参考；加减速时曲率变化及异步样本可能产生轨迹差异。验证编码器换算与固定原点坐标轴，不代表地面定位精度。')
def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--before',type=Path,required=True)
    p.add_argument('--after',type=Path,required=True)
    p.add_argument('--case',choices=('arc_ccw','arc_cw','heading_forward'),required=True)
    p.add_argument('--out',type=Path,required=True)
    a=p.parse_args()
    if a.out.exists():p.error('禁止覆盖旧结果')
    def pose(path):return json.loads(path.read_text(encoding='utf-8'))[-1]['odom']['pose']
    result=check_increment(pose(a.before),pose(a.after),a.case)
    a.out.write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8')
    print(json.dumps(result,ensure_ascii=False,indent=2))
    if not result['passed']:raise RuntimeError('里程计轨迹对照不满足判据')
if __name__=='__main__':main()
