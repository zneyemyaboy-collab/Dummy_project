"""Standalone ROS preview validation, no hardware interfaces."""
from pathlib import Path
import json
import subprocess
import sys
import tempfile
import time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from control_msgs.action import FollowJointTrajectory as Action
from dummy_driver.ref_action import demo_goal, normalize

def main():
    rclpy.init(args=[])
    node=Node("direct_preview_check")
    client=ActionClient(node,Action,"/dummy_ref_preview/follow_joint_trajectory")
    try:
        with tempfile.TemporaryDirectory() as folder:
            output=Path(folder)/"preview.json"
            proc=subprocess.Popen([sys.executable,"-B","host.py","--ros-local","--preview",str(output)])
            try:
                assert client.wait_for_server(timeout_sec=18.)
                goal=demo_goal("moveit")
                def wait(f):
                    rclpy.spin_until_future_complete(node,f,timeout_sec=20.)
                    assert f.done()
                    return f.result()
                handle=wait(client.send_goal_async(goal))
                assert handle.accepted
                result=wait(handle.get_result_async())
                assert proc.wait(timeout=12)==0
                assert result.status==6 and result.result.error_code==-1
                assert json.loads(output.read_text())==normalize(goal).as_dict()
                print("PREVIEW_MATCH_ROS_OK, no execution or fake success")
            finally:
                if proc.poll() is None:
                    proc.terminate()
                    proc.wait(timeout=6)
    finally:
        client.destroy()
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=="__main__":
    main()
