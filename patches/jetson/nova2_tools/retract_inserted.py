#!/usr/bin/env python3
"""Home withdraws to the pre-insertion pose before normal homing."""
import sys,rclpy
from insert_back import Retreat,run

def main():
 rclpy.init();n=Retreat()
 try:
  # Process presence never grants permission. Check here and again before
  # dispatch in insert_back.run, even with a warm adapter.
  if not n.action.wait_for_server(timeout_sec=20):
   raise RuntimeError('退枪轨迹服务不可用，未开始规划')
  run(n,confirmed=True);return 0
 except (Exception,KeyboardInterrupt) as error:print('INSERT_RETRACT_REFUSED:',error);return 2
 finally:n.destroy_node();rclpy.shutdown()
if __name__=='__main__':sys.exit(main())
