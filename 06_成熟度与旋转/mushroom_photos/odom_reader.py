"""Optional passive ROS odometry subscriber. Never opens a serial port or starts a driver."""
import json
import math
import time


def main():
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_sensor_data

    def receive(msg):
        stamp = time.monotonic_ns()
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        tw = msg.twist.twist
        if not all(math.isfinite(x) for x in (p.x, p.y, q.x, q.y, q.z, q.w, tw.linear.x, tw.linear.y, tw.angular.z)):
            return
        if abs(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w - 1) > .05:
            return
        yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))
        print(json.dumps(dict(type="odom", frame=msg.header.frame_id, child=msg.child_frame_id,
                              received_ns=stamp, ros_ns=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec,
                              x_m=p.x, y_m=p.y, yaw_rad=yaw, vx_m_s=tw.linear.x, vy_m_s=tw.linear.y,
                              wz_rad_s=tw.angular.z), allow_nan=False), flush=True)

    rclpy.init(args=[])
    node = rclpy.create_node("maturity_odom_reader", enable_rosout=False, start_parameter_services=False)
    try:
        node.create_subscription(Odometry, "/odom", receive, qos_profile_sensor_data)
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
