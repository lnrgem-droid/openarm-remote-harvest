"""Independent CAN1 CH7 position node; RC frames come from can0_control."""
import json
import math
from pathlib import Path
import signal
import time

import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rcl_interfaces.msg import ParameterDescriptor
from ament_index_python.packages import get_package_share_directory
from std_msgs.msg import String

from .rc_calibrate import Frame
from .rc_normalize import build_maps
from .lift_control import LiftWorker
from .lift_driver.ros_ucan401 import RosCanBus


class Can1Control(Node):
    def __init__(self):
        super().__init__('rc_can1_control')
        share = Path(get_package_share_directory('rc_chassis_control'))
        defaults = dict(calibration_file=str(share/'config/calibration.json'),
                        rc_frames_topic='/rc_receiver/frames',
                        rc_timeout=.3, neutral_hold=.3, switch_tolerance=80.,
                        lift_enable_output=False, lift_can_interface='can1',
                        lift_transport='ucan401_bridge',
                        lift_node_id=7, lift_distance_mm=100., lift_rpm=240.,
                        lift_accel=4., lift_decel=4., lift_encoder=10000,
                        lift_lead_mm=10.)
        for key, value in defaults.items():
            self.declare_parameter(key, value, ParameterDescriptor(read_only=True))
        params = {key: self.get_parameter(key).value for key in defaults}
        document = json.loads(Path(params['calibration_file']).read_text(encoding='utf-8'))
        maps, warnings = build_maps(document, 20., 20., 20., params['switch_tolerance'])
        for warning in warnings:
            self.get_logger().warn(warning)
        if params['lift_transport'] not in ('ucan401_bridge', 'socketcan'):
            raise ValueError('lift_transport must be ucan401_bridge or socketcan')
        self.bus = RosCanBus(self, params['lift_node_id']) if params['lift_transport'] == 'ucan401_bridge' else None
        self.worker = LiftWorker(maps.get(7), params, bus_factory=(lambda: self.bus) if self.bus else None)
        self.frame = None
        self.error = None
        self.closed = False
        self.last_status = 0.
        self.subscription = self.create_subscription(
            String, params['rc_frames_topic'], self.on_frame, 1)
        self.status = self.create_publisher(String, '/rc_can1/status', 1)
        self.timer = self.create_timer(.02, self.tick)
        self.worker.start()
        self.get_logger().info(f'CAN1={params["lift_can_interface"]}; '
                               f'output={params["lift_enable_output"]}; CH7 upper=+1 middle=0 lower=-1')

    def on_frame(self, message):
        try:
            data = json.loads(message.data)
            channels, flags, stamp = data['channels'], data['flags'], data['timestamp']
            if (len(channels) != 18 or any(type(v) is not int or not 0 <= v <= 2047 for v in channels)
                    or type(flags) is not int or not 0 <= flags <= 255
                    or not isinstance(stamp, (float, int)) or not math.isfinite(stamp)
                    or stamp > time.monotonic()):
                raise ValueError('Invalid receiver frame')
            # Both launch processes run on the same host: retain acquisition monotonic time.
            # Delivery never makes an old frame fresh again.
            self.frame = Frame(tuple(channels), flags, stamp)
            self.error = data.get('error')
        except (KeyError, TypeError, ValueError) as exc:
            self.frame, self.error = None, str(exc)

    def tick(self):
        now = time.monotonic()
        self.worker.offer(self.frame, now, self.error)
        if now-self.last_status >= 1.:
            self.last_status = now
            details = self.worker.status()
            if self.bus:
                details['can1_communication'] = self.bus.stats()
            status = json.dumps(details, ensure_ascii=False)
            self.status.publish(String(data=status))
            self.get_logger().info(status)

    def close(self):
        if self.closed:
            return
        self.closed = True
        self.timer.cancel()
        self.worker.close()


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = None
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))
    try:
        node = Can1Control()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
