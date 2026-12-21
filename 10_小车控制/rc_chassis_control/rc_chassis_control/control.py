"""Pure controller: calibrated RC -> chassis commands, no ROS or serial writes."""
from dataclasses import dataclass
import math

@dataclass(frozen=True)
class Command:
    gear: int = 1
    vx: float = 0.
    vy: float = 0.
    wz: float = 0.  # degrees per second

class Controller:
    def __init__(self,maps,linear_limits=(.1,.2,.3),angular_limits=(10.,20.,30.),
                 acceleration=.2,angular_acceleration=20.,timeout=.3,
                 neutral_hold=.3,stop_hold=.2,throttle_channel=2,steering_channel=1):
        axes=(throttle_channel,steering_channel)
        if any(type(ch) is not int or not 1<=ch<=16 or ch in (5,8) for ch in axes) or len(set(axes))!=2:
            raise ValueError('axis channels must be distinct analog channels')
        if not {*axes,5,8}.issubset(maps):
            raise ValueError('selected axes, CH5 and CH8 need complete calibration')
        if any(maps[ch].kind!='axis' for ch in axes):
            raise ValueError('selected channels need axis calibration')
        self.throttle_channel,self.steering_channel=axes
        self.inputs=None
        self.neutral_conditions=None
        limits=tuple(linear_limits)+tuple(angular_limits)
        if len(linear_limits)!=3 or len(angular_limits)!=3 or any(not math.isfinite(v) or v<=0 for v in limits):
            raise ValueError('need three positive finite speed limits')
        if any(v>1.5 for v in linear_limits):
            raise ValueError('linear limits exceed rated 1.5m/s')
        if any(not math.isfinite(v) or v<=0 for v in
               (acceleration,angular_acceleration,timeout,neutral_hold,stop_hold)):
            raise ValueError('rates and timeouts must be positive finite')
        self.maps=maps
        self.linear_limits=tuple(linear_limits)
        self.angular_limits=tuple(angular_limits)
        self.acceleration=acceleration
        self.angular_acceleration=angular_acceleration
        self.timeout=timeout
        self.neutral_hold=neutral_hold
        self.stop_hold=stop_hold
        self.command=Command()
        self.state='WAIT_SIGNAL'
        self.armed=False
        self.neutral_since=None
        self.stopped_since=None
        self.speed_label=None

    def fault(self,state):
        self.armed=False
        self.neutral_since=None
        self.stopped_since=None
        self.state=state
        self.command=Command(self.command.gear)
        return self.command

    def slew(self,target,dt):
        old=self.command
        dx,dy=target.vx-old.vx,target.vy-old.vy
        length=math.hypot(dx,dy)
        allowed=self.acceleration*dt
        if length>allowed:
            dx,dy=dx*allowed/length,dy*allowed/length
        delta=target.wz-old.wz
        cap=self.angular_acceleration*dt
        wz=old.wz+max(-cap,min(cap,delta))
        self.command=Command(old.gear,old.vx+dx,old.vy+dy,wz)
        return self.command

    def update(self,frame,now,dt,stopped=True,permit=True,feedback_gear=None):
        self.inputs=None
        self.neutral_conditions=None
        if not permit:
            return self.fault('OUTPUT_BLOCKED')
        if frame is None or not frame.healthy or now-frame.timestamp>self.timeout:
            return self.fault('RC_LOST')
        dt=max(0.,min(.1,dt))
        tc,sc=self.throttle_channel,self.steering_channel
        tr,sr=frame.channels[tc-1],frame.channels[sc-1]
        throttle,_=self.maps[tc].evaluate(tr)
        steering,_=self.maps[sc].evaluate(sr)
        self.inputs={'throttle_channel':tc,'steering_channel':sc,
                     'throttle_raw':tr,'steering_raw':sr,
                     'throttle':throttle,'steering':steering}
        mode_value,mode=self.maps[5].evaluate(frame.channels[4])
        speed_value,speed=self.maps[8].evaluate(frame.channels[7])
        if mode_value is None or speed_value is None:
            return self.fault('INVALID_SWITCH')
        requested={'upper':1,'middle':6,'lower':8}[mode]
        index={'upper':0,'middle':1,'lower':2}[speed]
        self.speed_label=speed
        current=self.command.gear
        if requested!=current:
            self.armed=False
            self.neutral_since=None
            cmd=self.slew(Command(current),dt)
            self.state='PARK_PENDING' if requested==1 else 'MODE_CHANGE'
            command_zero=max(abs(cmd.vx),abs(cmd.vy),abs(cmd.wz))<1e-6
            if command_zero and stopped:
                if self.stopped_since is None:
                    self.stopped_since=now
                if now-self.stopped_since>=self.stop_hold:
                    self.command=Command(requested)
                    self.stopped_since=None
            else:
                self.stopped_since=None
            return self.command
        self.stopped_since=None
        if requested==1:
            return self.fault('PARKED')
        if not self.armed:
            self.command=Command(current)
            gear_ok=feedback_gear is None or feedback_gear==current
            neutral=abs(throttle)<1e-9 and abs(steering)<1e-9
            self.state='WAIT_NEUTRAL'
            self.neutral_conditions={'throttle_centered':abs(throttle)<1e-9,
                                     'steering_centered':abs(steering)<1e-9,
                                     'chassis_stopped':stopped,'gear_matches':gear_ok}
            if neutral and stopped and gear_ok:
                if self.neutral_since is None:
                    self.neutral_since=now
                if now-self.neutral_since>=self.neutral_hold:
                    self.armed=True
                    self.state='READY'
            else:
                self.neutral_since=None
            return self.command
        vmax=self.linear_limits[index]
        vx=throttle*vmax
        vy=steering*vmax if requested==8 else 0.
        wz=steering*self.angular_limits[index] if requested==6 else 0.
        length=math.hypot(vx,vy)
        if length>vmax:
            vx,vy=vx*vmax/length,vy*vmax/length
        self.state='ACTIVE'
        return self.slew(Command(current,vx,vy,wz),dt)

