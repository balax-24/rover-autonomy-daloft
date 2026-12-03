"""ROS 2 OpenVINS / VINS-Fusion / RealSense odometry -> Daloft UDP ExternalNavBridge.

Subscribes to a ROS 2 nav_msgs/Odometry topic (e.g. /ov_msckf/odomimu or
/vins_estimator/odometry) and streams validated JSON packets to server.py's
ExternalNavBridge UDP listener (`ext_nav_udp`, default 127.0.0.1:14600).
"""
import argparse
import json
import math
import socket
import time


def odom_to_udp_payload(
    px: float,
    py: float,
    pz: float,
    vx: float,
    vy: float,
    vz: float,
    qw: float,
    qx: float,
    qy: float,
    qz: float,
    cov_xy: float = 0.03,
    frame: str = "enu",
) -> dict:
    """Build a normalized UDP JSON packet compatible with ExternalNavBridge."""
    cov = max(0.001, float(cov_xy))
    # Map covariance to a normalized [0.1, 1.0] quality score for mission gating
    quality = max(0.1, min(1.0, round(1.0 - cov * 0.4, 3)))
    pos_key = "position_enu" if frame.lower() == "enu" else "position_ned"
    vel_key = "velocity_enu" if frame.lower() == "enu" else "velocity_ned"
    return {
        "frame": frame.lower(),
        pos_key: [round(float(px), 4), round(float(py), 4), round(float(pz), 4)],
        vel_key: [round(float(vx), 4), round(float(vy), 4), round(float(vz), 4)],
        "q": [round(float(qw), 5), round(float(qx), 5), round(float(qy), 5), round(float(qz), 5)],
        "cov_xy": round(cov, 4),
        "quality": quality,
        "ts": round(time.time(), 4),
    }


def run_ros2_bridge(topic: str, udp_host: str, udp_port: int, frame: str) -> None:
    try:
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
        from nav_msgs.msg import Odometry
    except ImportError as exc:
        raise RuntimeError(
            "ROS 2 (rclpy + nav_msgs) is not installed in this Python environment. "
            "Source your ROS 2 setup.bash (e.g. /opt/ros/humble/setup.bash) or use --self-test."
        ) from exc

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    target = (udp_host, int(udp_port))

    class OpenVINSUdpForwarder(Node):
        def __init__(self):
            super().__init__("daloft_openvins_udp_bridge")
            qos = QoSProfile(
                reliability=ReliabilityPolicy.BEST_EFFORT,
                history=HistoryPolicy.KEEP_LAST,
                depth=1,
            )
            self.sub = self.create_subscription(Odometry, topic, self._on_odom, qos)
            self.sent = 0
            self.get_logger().info(f"Forwarding {topic} ({frame}) -> udp://{udp_host}:{udp_port}")

        def _on_odom(self, msg: Odometry):
            p = msg.pose.pose.position
            o = msg.pose.pose.orientation
            v = msg.twist.twist.linear
            cov_vals = list(getattr(msg.pose, "covariance", []))
            cov_x = float(cov_vals[0]) if len(cov_vals) > 0 and cov_vals[0] > 0 else 0.03
            cov_y = float(cov_vals[7]) if len(cov_vals) > 7 and cov_vals[7] > 0 else 0.03
            cov_xy = max(cov_x, cov_y)
            if not all(math.isfinite(x) for x in (p.x, p.y, p.z, v.x, v.y, v.z, o.w, o.x, o.y, o.z, cov_xy)):
                return
            pkt = odom_to_udp_payload(
                p.x, p.y, p.z, v.x, v.y, v.z,
                o.w, o.x, o.y, o.z,
                cov_xy=cov_xy, frame=frame,
            )
            sock.sendto(json.dumps(pkt).encode("utf-8"), target)
            self.sent += 1

    rclpy.init()
    node = OpenVINSUdpForwarder()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
        sock.close()


def run_self_test(udp_host: str, udp_port: int, hz: float = 20.0, duration_s: float = 3.0) -> None:
    """Emit synthetic smooth VIO figure-8 packets to verify ExternalNavBridge + MAVLink #331."""
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    target = (udp_host, int(udp_port))
    dt = 1.0 / max(1.0, float(hz))
    steps = max(1, int(float(duration_s) * float(hz)))
    try:
        for i in range(steps):
            t = i * dt
            pkt = odom_to_udp_payload(
                px=0.5 * math.sin(t),
                py=0.3 * math.cos(t),
                pz=12.0,
                vx=0.5 * math.cos(t),
                vy=-0.3 * math.sin(t),
                vz=0.0,
                qw=1.0, qx=0.0, qy=0.0, qz=0.0,
                cov_xy=0.02,
                frame="enu",
            )
            sock.sendto(json.dumps(pkt).encode("utf-8"), target)
            time.sleep(dt)
    finally:
        sock.close()


def main():
    parser = argparse.ArgumentParser(description="Forward OpenVINS/ROS2 Odometry to Daloft ExternalNavBridge")
    parser.add_argument("--topic", default="/ov_msckf/odomimu", help="ROS 2 Odometry topic")
    parser.add_argument("--udp", default="127.0.0.1:14600", help="Target ExternalNavBridge host:port")
    parser.add_argument("--frame", choices=("enu", "ned"), default="enu", help="Incoming odometry frame")
    parser.add_argument("--self-test", action="store_true", help="Stream 3s synthetic ENU VIO packets without ROS")
    args = parser.parse_args()
    host, port_str = args.udp.rsplit(":", 1)
    if args.self_test:
        run_self_test(host, int(port_str))
    else:
        run_ros2_bridge(args.topic, host, int(port_str), args.frame)


if __name__ == "__main__":
    main()
