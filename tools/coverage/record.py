"""Record the camera pose (+ drone speed, camera_info) to JSONL for analyse.py.

    python3 tools/coverage/record.py out.jsonl      # same ROS_DOMAIN_ID as the run; Ctrl-C to stop
Works on a bag replay or the real drone too (needs /skyscan/camera/pose and camera_info).
"""
import json, sys, time, rclpy
from geometry_msgs.msg import PoseStamped, TwistStamped
from sensor_msgs.msg import CameraInfo
rclpy.init(); n = rclpy.create_node("cov_recorder"); out = open(sys.argv[1], "w"); st = {}
def cam(m):
    p, q = m.pose.position, m.pose.orientation
    out.write(json.dumps({"t": m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, "wall": time.time(), "p": [p.x, p.y, p.z],
                          "q": [q.w, q.x, q.y, q.z], "v": st.get("v"), "K": st.get("K")}) + "\n")
n.create_subscription(PoseStamped, "/skyscan/camera/pose", cam, 50)
n.create_subscription(TwistStamped, "/mavros/local_position/velocity_local", lambda m: st.__setitem__("v", [m.twist.linear.x, m.twist.linear.y]), 10)
n.create_subscription(CameraInfo, "/skyscan/camera/camera_info", lambda m: st.__setitem__("K", [list(m.k), m.width, m.height]), 10)
try:
    rclpy.spin(n)
except KeyboardInterrupt:
    pass
out.close()
