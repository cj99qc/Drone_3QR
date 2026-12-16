import json
import math
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, PoseStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, String
from .pid_controller import PID, SlewLimiter
from .coordinate_transform import quaternion_matrix
from .qr_detector import IDS, stamp

WAYPOINTS = [(x,y,2.5) for x,y in
             [(0,0),(6,0),(6,1.5),(0,1.5),(0,3),(6,3),(6,4.5),(0,4.5)]]


class Mission:
    def __init__(self, tolerance=.1, timeout=180., hover=1., frames=5):
        self.tol, self.timeout = tolerance, timeout
        self.hover, self.frames = max(1.,hover), max(5,frames)
        self.state = 'INITIALIZE'
        self.target = WAYPOINTS[0]
        self.index = self.completed = self.retry = 0
        self.seen = set()
        self.settled = self.start = None
        self.cooldown = 0.

    def update(self,t,p,speed,frame,ready):
        if self.state in ('DONE','ERROR'):
            return
        if self.start is None:
            if not ready:
                return
            self.start = t
            self.home = (0., 0., 0.)
            self.state = 'TAKEOFF'
        if not ready or t-self.start >= self.timeout:
            self.state = 'ERROR'
            return
        codes = frame['codes']
        if self.state == 'SEARCH' and t>=self.cooldown:
            for name in sorted(IDS.intersection(codes)-self.seen):
                self.name = name
                self.detected = t
                self.anchor = codes[name]['xy']
                self.target = (*self.anchor,2.5)
                self.state = 'CONFIRM'
                self.settled = None
                break
        stable = math.dist(p,self.target)<self.tol and speed<.09
        if not stable:
            self.settled = None
        elif self.settled is None:
            self.settled = t
        held = 0 if self.settled is None else t-self.settled
        if self.state == 'CONFIRM':
            obs = codes.get(self.name)
            if t-self.detected>6:
                self.cooldown = t+1
                self.state = 'RESUME'
            elif (held>=self.hover and obs and obs['count']>=self.frames
                  and 0<=t-obs['t']<.2 and math.dist(obs['xy'],self.anchor)<.15):
                self.state = 'REPORT'
                self.seen.add(self.name)
                x,y = obs['xy']
                return dict(id=self.name,x=x,y=y,z=.25)
        elif self.state == 'REPORT':
            if self.seen == IDS:
                self.target = WAYPOINTS[0]
                self.settled = None
                self.state = 'RETURN_HOME'
            else:
                self.state = 'RESUME'
        elif self.state == 'RETURN_HOME':
            if held >= .5:
                self.target = self.home
                self.settled = None
                self.state = 'LANDING'
        elif self.state == 'LANDING':
            # The 12 cm collision box rests with its centre 6 cm above ground.
            if abs(p[2] - .06) > .003 or speed > .025:
                self.settled = None
            elif held >= .5:
                self.state = 'DONE'
        elif self.state == 'RESUME':
            self.target = WAYPOINTS[self.index]
            self.settled = None
            self.state = 'SEARCH'
        elif held>=.2:
            self.completed += 1
            self.index += -1 if self.retry else 1
            if self.index==len(WAYPOINTS):
                self.retry = 1
                self.index -= 2
            if self.index<0:
                self.state = 'ERROR'
                return
            self.target = WAYPOINTS[self.index]
            self.state = 'SEARCH'
            self.settled = None


class Controller(Node):
    def __init__(self):
        super().__init__('search_controller')
        param = lambda k,v: self.declare_parameter(k,v).value
        self.m = Mission(param('position_tolerance',.1),param('mission_timeout',180.),
                         param('hover_seconds',1.),param('confirm_frames',5))
        gains = param('gains',[1.1,0.,.06])
        limit = param('max_velocity',.5)
        accel = param('acceleration',.9)
        self.axes = [PID(*gains,limit) for _ in range(3)]
        self.limiters = [SlewLimiter(accel) for _ in range(3)]
        self.odom = self.frame = self.last = None
        self.enable = self.create_publisher(Bool,'/X3/enable',1)
        self.cmd = self.create_publisher(Twist,'/X3/gazebo/command/twist',1)
        self.found = self.create_publisher(String,'/qr/found',10)
        self.pose = self.create_publisher(PoseStamped,'/qr/box_pose',10)
        self.status = self.create_publisher(String,'/qr/status',10)
        self.create_subscription(Odometry,'/model/x3/odometry',self.receive,5)
        self.create_subscription(String,'/qr/frame',self.observe,2)
        self.create_timer(.05,self.step)
        from rclpy.clock import Clock, ClockType
        self.create_timer(3.,self.diagnose,clock=Clock(clock_type=ClockType.STEADY_TIME))

    def diagnose(self):
        if self.m.start is not None:
            return
        t = self.get_clock().now().nanoseconds*1e-9
        odom_age = t-stamp(self.odom) if self.odom is not None else math.inf
        frame_age = t-self.frame['t'] if self.frame else math.inf
        self.get_logger().warning(
            f'Waiting for takeoff: clock={t:.2f}s odom_age={odom_age:.3f}s '
            f'frame_age={frame_age:.3f}s enable_subs={self.enable.get_subscription_count()} '
            f'cmd_subs={self.cmd.get_subscription_count()} '
            f'cmd_publishers={self.count_publishers(self.cmd.topic_name)} state={self.m.state}')

    def receive(self,msg):
        self.odom = msg

    def observe(self,msg):
        self.frame = json.loads(msg.data)

    def step(self):
        now = self.get_clock().now()
        t = now.nanoseconds*1e-9
        # Classic can dispatch multiple timer callbacks per /clock sample.
        # Only advance control and watchdogs when simulation time advances.
        if t == self.last:
            return
        dt = t-self.last if self.last is not None else .05
        self.last = t
        m = self.m
        old = m.state
        if self.odom is None or t<=0:
            return
        pos,q = self.odom.pose.pose.position,self.odom.pose.pose.orientation
        v = self.odom.twist.twist.linear
        p = np.array([pos.x,pos.y,pos.z])
        try:
            rot = quaternion_matrix((q.x,q.y,q.z,q.w))
        except ValueError:
            rot = np.eye(3)
            m.state = 'ERROR'
        velocity = rot @ [v.x,v.y,v.z]
        valid = (np.isfinite([p,velocity]).all() and 0<dt<=.3 and
                 abs(t-stamp(self.odom))<.35 and self.count_publishers(self.cmd.topic_name)==1)
        ready = bool(valid and self.frame and abs(t-self.frame['t'])<.8 and
                     self.enable.get_subscription_count() and self.cmd.get_subscription_count())
        if not valid and m.start is not None:
            m.state = 'ERROR'
        report = m.update(t,p,np.linalg.norm(velocity),self.frame,ready)
        if old!=m.state:
            if m.state == 'ERROR':
                self.get_logger().error(
                    f'Flight stopped from {old}: dt={dt:.4f} valid={valid} '
                    f'ready={ready} elapsed={t-m.start if m.start is not None else 0:.2f}')
                self.get_logger().error(
                    f'odom_age={t-stamp(self.odom):.3f} frame_age={t-self.frame["t"] if self.frame else math.inf:.3f} '
                    f'publishers={self.count_publishers(self.cmd.topic_name)} '
                    f'enable_subs={self.enable.get_subscription_count()} cmd_subs={self.cmd.get_subscription_count()}')
            self.get_logger().info(f'{t:.2f} {m.state} waypoint {m.index}')
            for axis in self.axes:
                axis.reset()
            if m.state=='TAKEOFF':
                self.enable.publish(Bool(data=True))
        if m.start is None:
            return
        cmd = Twist()
        landed = m.state == 'DONE' and m.target[2] == 0.
        if landed and old != 'DONE':
            self.enable.publish(Bool(data=False))
        if m.state!='ERROR' and not landed:
            world = [lim.step(axis.step(e,dt),dt) for axis,lim,e in
                     zip(self.axes,self.limiters,m.target-p)]
            cmd.linear.x,cmd.linear.y,cmd.linear.z = map(float,rot.T @ world)
            cmd.angular.z = float(np.clip(-math.atan2(rot[1,0],rot[0,0]),-.4,.4))
        self.cmd.publish(cmd)
        if report:
            self.found.publish(String(data=json.dumps(report)))
            pose = PoseStamped()
            pose.header.frame_id = 'world'
            pose.header.stamp = now.to_msg()
            pose.pose.orientation.w = 1.
            pose.pose.position.x,pose.pose.position.y,pose.pose.position.z = report['x'],report['y'],.25
            self.pose.publish(pose)
        if old not in ('DONE','ERROR'):
            self.status.publish(String(data=json.dumps(dict(t=t-m.start,state=m.state,
                p=p.tolist(),v=velocity.tolist(),target=m.target,completed=m.completed,
                detection=getattr(m,'detected',m.start)-m.start,report=report))))


def main():
    rclpy.init()
    node = Controller()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
