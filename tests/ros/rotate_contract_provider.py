"""Separate host process; actual C ROS adapter, simulated mechanism only."""
import argparse
import ctypes
import signal
import time
import rclpy
from std_srvs.srv import Trigger

def main():
    parser=argparse.ArgumentParser();parser.add_argument('--library',required=True)
    parser.add_argument('--ready',action='store_true');args=parser.parse_args()
    rclpy.init();node=rclpy.create_node('rotate_contract_provider')
    def control(req,response):response.success=True;return response
    control_service=node.create_service(Trigger,'control_rpc',control)
    library=ctypes.CDLL(args.library)
    library.rotate_native_start.argtypes=[ctypes.c_void_p,ctypes.c_int]
    library.rotate_native_stop.argtypes=[ctypes.c_void_p]
    assert library.rotate_native_start(node.handle.pointer,int(args.ready))==0
    running=True
    def stop(signum,frame):
        nonlocal running
        running=False
    signal.signal(signal.SIGTERM,stop);signal.signal(signal.SIGINT,stop)
    try:
        while running:
            assert library.rotate_native_tick()==0
            rclpy.spin_once(node,timeout_sec=0)
            time.sleep(0.01)
    finally:
        library.rotate_native_stop(node.handle.pointer);node.destroy_node();rclpy.shutdown()

if __name__=='__main__':main()
