#!/usr/bin/env python3
"""Release one local controller's startup hold after the launcher's RUN gate."""
import argparse
import sys

import rclpy
from std_srvs.srv import SetBool


def release(node, role):
    service = f"/{role}/openarm_gravity_pd/startup_hold"
    client = node.create_client(SetBool, service)
    if not client.wait_for_service(timeout_sec=12.0):
        raise RuntimeError(f"未发现 ROS 服务 {service}，未发送请求")
    print(f"  {service} 已就绪，发送一次解除保持请求", flush=True)
    future = client.call_async(SetBool.Request(data=False))
    rclpy.spin_until_future_complete(node, future, timeout_sec=8.0)
    if not future.done():
        raise RuntimeError(f"{service} 应答超时，解除状态未确认")
    reply = future.result()
    if reply is None or not reply.success:
        raise RuntimeError(f"{service} 拒绝解除：{reply.message if reply else '无应答'}")
    print(f"  {service} 已确认解除", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("role", choices=("leader", "follower"))
    role = parser.parse_args().role
    rclpy.init(args=[])
    try:
        node = rclpy.create_node(f"openarm_release_{role}_startup_hold")
        try:
            release(node, role)
        finally:
            node.destroy_node()
    except Exception as exc:
        print(f"ERROR: {'主臂' if role == 'leader' else '从臂'}启动位保持未确认解除：{exc}", file=sys.stderr)
        return 1
    finally:
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
