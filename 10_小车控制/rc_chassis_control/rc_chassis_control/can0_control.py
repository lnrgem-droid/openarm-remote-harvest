"""ROS 2 RC chassis controller. SWB ignored; preview is the default."""
from dataclasses import asdict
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
from yhs_can_interfaces.msg import CtrlCmd, ChassisInfoFb
from .rc_calibrate import Receiver
from .rc_normalize import build_maps
from .control import Controller, Command

class RcChassisControl(Node):
    def __init__(self):
        super().__init__('rc_chassis_control')
        shared=Path(get_package_share_directory('rc_chassis_control'))
        defaults={
            'calibration_file':str(shared/'config/calibration.json'),
            'serial_port':'/dev/rc485','serial_baud':115200,
            'enable_output':False,'ctrl_topic':'/ctrl_cmd',
            'rc_frames_topic':'/rc_receiver/frames',
            'throttle_channel':2,'steering_channel':1,
            'feedback_topic':'/chassis_info_fb',
            'preview_topic':'/rc_chassis/preview','status_topic':'/rc_chassis/status',
            'throttle_deadzone':20.,'steering_deadzone':20.,'switch_tolerance':80.,
            'linear_limits':[.1,.2,.3],'angular_limits':[10.,20.,30.],
            'acceleration':.2,'angular_acceleration':20.,
            'rc_timeout':.3,'feedback_timeout':.5,
            'neutral_hold':.3,'stop_hold':.2,
            'stopped_linear_threshold':.02,'stopped_angular_threshold':2.,
        }
        for name,value in defaults.items():
            self.declare_parameter(name,value,ParameterDescriptor(read_only=True))
        self.p={name:self.get_parameter(name).value for name in defaults}
        self.enabled=self.p['enable_output']
        if self.p['serial_baud']<=0 or self.p['feedback_timeout']<=0:
            raise ValueError('invalid baud or feedback timeout')
        if min(self.p['stopped_linear_threshold'],self.p['stopped_angular_threshold'])<=0:
            raise ValueError('invalid stopped thresholds')
        document=json.loads(Path(self.p['calibration_file']).expanduser().read_text())
        maps,warnings=build_maps(document,20.,self.p['throttle_deadzone'],
                                self.p['steering_deadzone'],self.p['switch_tolerance'],
                                throttle_channel=self.p['throttle_channel'],
                                steering_channel=self.p['steering_channel'])
        for warning in warnings:
            self.get_logger().warn(warning)
        self.controller=Controller(maps,
            throttle_channel=self.p['throttle_channel'],steering_channel=self.p['steering_channel'],
            linear_limits=self.p['linear_limits'],angular_limits=self.p['angular_limits'],
            acceleration=self.p['acceleration'],angular_acceleration=self.p['angular_acceleration'],
            timeout=self.p['rc_timeout'],neutral_hold=self.p['neutral_hold'],stop_hold=self.p['stop_hold'])
        self.feedback=None
        self.feedback_time=0.
        self.synchronized=False
        self.last_tick=time.monotonic()
        self.last_status=0.
        self.closed=False
        self.preview=self.create_publisher(CtrlCmd,self.p['preview_topic'],1)
        self.status=self.create_publisher(String,self.p['status_topic'],1)
        self.feedback_sub=self.create_subscription(
            ChassisInfoFb,self.p['feedback_topic'],self.on_feedback,1)
        self.output=None
        if self.enabled:
            existing=self.get_publishers_info_by_topic(self.p['ctrl_topic'])
            if existing:
                raise RuntimeError('ctrl_topic already has a publisher; stop it before starting')
            self.output=self.create_publisher(CtrlCmd,self.p['ctrl_topic'],1)
        self.rc_frames=self.create_publisher(String,self.p['rc_frames_topic'],1)
        self.receiver=Receiver(self.p['serial_port'],self.p['serial_baud'])
        self.receiver.__enter__()
        self.timer=self.create_timer(.02,self.tick)
        self.get_logger().info(
            f'{"OUTPUT ENABLED" if self.enabled else "PREVIEW ONLY"}; SWB/CH9 ignored; '
            f'port={self.p["serial_port"]}; ctrl={self.p["ctrl_topic"]}')

    def on_feedback(self,message):
        self.feedback=message
        self.feedback_time=time.monotonic()

    def feedback_condition(self,now):
        if self.feedback is None or now-self.feedback_time>self.p['feedback_timeout']:
            return False,False,None,'WAIT_FEEDBACK'
        feedback=self.feedback
        io=feedback.io_fb
        values=(feedback.ctrl_fb.ctrl_fb_x_linear,
                feedback.ctrl_fb.ctrl_fb_y_linear,feedback.ctrl_fb.ctrl_fb_z_angular)
        if any(not math.isfinite(value) for value in values):
            return False,False,None,'INVALID_FEEDBACK'
        gear=int(feedback.ctrl_fb.ctrl_fb_gear)
        if gear not in (1,6,8):
            return False,False,None,'UNSUPPORTED_FEEDBACK_GEAR'
        stopped=(max(abs(values[0]),abs(values[1]))<self.p['stopped_linear_threshold']
                 and abs(values[2])<self.p['stopped_angular_threshold'])
        if io.io_fb_estop or io.io_fb_joypad_ctrl or io.io_fb_charge_state or io.io_fb_charger_sign:
            return False,stopped,gear,'CHASSIS_BLOCKED'
        if feedback.error_fb.error_fb_level:
            return False,stopped,gear,'CHASSIS_ERROR'
        motor=feedback.motor_fb
        enables=[getattr(motor,'motor_cmd_'+kind+'_enable_'+wheel)
                 for kind in ('drive','steering') for wheel in ('lf','lr','rf','rr')]
        if not all(enables):
            return False,stopped,gear,'MOTOR_DISABLED'
        return True,stopped,gear,'OK'

    @staticmethod
    def message(command):
        message=CtrlCmd()
        message.ctrl_cmd_gear=command.gear
        message.ctrl_cmd_x_linear=float(command.vx)
        message.ctrl_cmd_y_linear=float(command.vy)
        message.ctrl_cmd_z_angular=float(command.wz)
        return message

    def other_publisher(self):
        infos=self.get_publishers_info_by_topic(self.p['ctrl_topic'])
        return len(infos)>1 or any(
            info.node_name!=self.get_name() or info.node_namespace!=self.get_namespace()
            for info in infos)

    def tick(self):
        now=time.monotonic()
        dt=now-self.last_tick
        self.last_tick=now
        frames=self.receiver.snapshot()
        frame=frames[-1] if frames else None
        error=self.receiver.error
        self.rc_frames.publish(String(data=json.dumps({
            'channels':list(frame.channels) if frame else [0]*18,
            'flags':frame.flags if frame else 12,
            'timestamp':frame.timestamp if frame else now, 'error':error})))
        if error:
            frame=None
        stopped=True
        permit=True
        gear=None
        feedback_reason='NOT_REQUIRED_IN_PREVIEW'
        conflict=False
        if self.enabled:
            permit,stopped,gear,feedback_reason=self.feedback_condition(now)
            conflict=self.other_publisher()
            permit=permit and not conflict
            if permit and not self.synchronized:
                # First output uses actual gear; never request parking while moving.
                self.controller.command=Command(gear)
                self.synchronized=True
        command=self.controller.update(frame,now,dt,stopped=stopped,
                                       permit=permit,feedback_gear=gear)
        if error:
            self.controller.state='SERIAL_ERROR'
        if self.enabled and not permit:
            self.controller.state='PUBLISHER_CONFLICT' if conflict else feedback_reason
        message=self.message(command)
        self.preview.publish(message)
        # Without an initial trusted chassis state do not request any gear.
        if self.output and self.synchronized:
            self.output.publish(message)
        if now-self.last_status>=1.:
            self.last_status=now
            status={'enable_output':self.enabled,'state':self.controller.state,
                    'armed':self.controller.armed,'speed':self.controller.speed_label,
                    'swb_ignored':True,'command':asdict(command),
                    'axes':self.controller.inputs,
                    'neutral_conditions':self.controller.neutral_conditions,
                    'speed_level':{'upper':'low','middle':'medium','lower':'high'}.get(self.controller.speed_label),
                    'rc_stats':self.receiver.stats(),'serial_error':error,
                    'feedback':feedback_reason,'publisher_conflict':conflict}
            text=json.dumps(status,ensure_ascii=False)
            self.status.publish(String(data=text))
            self.get_logger().info(text)

    def close(self):
        if self.closed:
            return
        self.closed=True
        self.timer.cancel()
        if self.output and self.synchronized and rclpy.ok():
            zero=self.message(self.controller.fault('SHUTDOWN'))
            for _ in range(3):
                self.output.publish(zero)
                rclpy.spin_once(self,timeout_sec=.02)
        self.receiver.__exit__(None,None,None)

def main(args=None):
    rclpy.init(args=args,signal_handler_options=SignalHandlerOptions.NO)
    node=None
    signal.signal(signal.SIGTERM,lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))
    try:
        node=RcChassisControl()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__=='__main__':
    main()

