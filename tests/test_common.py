"""Standalone ROS 2 motion tests; never run alongside the dashboard or Nav2."""
import math
import signal
import time
import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry

RADIUS = 0.03409
TRACK = 0.2391
RPM_FACTOR = 60 / (2 * math.pi * RADIUS)
MAX_RPM = 200.0


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class TestRobot(Node):
    def __init__(self):
        super().__init__('robot_motion_test')
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.sub = self.create_subscription(Odometry, '/odom', self.receive, qos_profile_sensor_data)
        self.pose = None
        self.last = 0.0
        self.yaw_total = 0.0
        self.v = self.w = 0.0
        self.peak = [0.0, 0.0]
        self.last_graph = 0.0

    def receive(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        v, w = msg.twist.twist.linear.x, msg.twist.twist.angular.z
        if not all(math.isfinite(x) for x in (p.x,p.y,yaw,v,w)):
            return
        if self.pose is not None:
            self.yaw_total += wrap(yaw-self.pose[2])
        self.pose = (p.x,p.y,yaw)
        self.v, self.w = v,w
        self.last = time.monotonic()
        self.peak[0] = max(self.peak[0], abs((v-w*TRACK/2)*RPM_FACTOR))
        self.peak[1] = max(self.peak[1], abs((v+w*TRACK/2)*RPM_FACTOR))

    def graph_check(self):
        pubs = self.get_publishers_info_by_topic('/cmd_vel')
        subs = self.get_subscriptions_info_by_topic('/cmd_vel')
        if len(pubs) != 1 or pubs[0].node_name != self.get_name():
            raise RuntimeError('Another /cmd_vel publisher detected or graph not ready')
        if len(subs) != 1 or subs[0].node_name != 'motor_bridge':
            raise RuntimeError('Expected exactly one /cmd_vel subscriber: motor_bridge')
        names = {name for name, ns in self.get_node_names_and_namespaces()}
        if names.intersection({'robot_web_dashboard','controller_server','bt_navigator','collision_monitor','slam_toolbox','explorer','explore_node'}):
            raise RuntimeError('Dashboard or autonomous stack detected; stop it before testing')
        self.last_graph = time.monotonic()

    def ready(self):
        end = time.monotonic()+5
        while time.monotonic()<end:
            rclpy.spin_once(self, timeout_sec=0.1)
        self.graph_check()
        self.check()
        if abs(self.v)>0.015 or abs(self.w)>0.08:
            raise RuntimeError('Robot is not stationary')

    def check(self):
        if self.pose is None or time.monotonic()-self.last>0.5:
            raise RuntimeError('Odometry feedback missing or stale')
        if time.monotonic()-self.last_graph>0.4:
            self.graph_check()

    def cmd(self, v=0.0, w=0.0):
        m=Twist(); m.linear.x=float(v); m.angular.z=float(w)
        self.pub.publish(m)

    def tick(self, v, w):
        self.check(); self.cmd(v,w)
        until=time.monotonic()+0.05
        while time.monotonic()<until:
            rclpy.spin_once(self, timeout_sec=max(0.0,until-time.monotonic()))
        self.check()

    def stop(self, seconds=1.5):
        end=time.monotonic()+seconds
        while time.monotonic()<end and rclpy.ok():
            self.cmd()
            rclpy.spin_once(self,timeout_sec=0.05)
            time.sleep(0.025)

    def settle(self):
        self.stop(); self.check()
        if abs(self.v)>0.015 or abs(self.w)>0.08:
            raise RuntimeError('Robot did not settle; aborting test')

    def straight(self, metres, speed):
        start=self.pose
        end=time.monotonic()+metres/speed*2+6
        while True:
            dx,dy=self.pose[0]-start[0],self.pose[1]-start[1]
            progress=dx*math.cos(start[2])+dy*math.sin(start[2])
            if progress>=metres: break
            if time.monotonic()>end: raise RuntimeError('Distance test timeout')
            if abs(wrap(self.pose[2]-start[2]))>math.radians(35):
                raise RuntimeError('Excess heading deviation')
            self.tick(speed,0)
        self.settle()
        dx,dy=self.pose[0]-start[0],self.pose[1]-start[1]
        print(f'Odom distance: {math.hypot(dx,dy):.3f} m; heading drift: {math.degrees(wrap(self.pose[2]-start[2])):.2f} deg')

    def rotate(self, degrees, rate):
        target=math.radians(degrees); start=self.yaw_total
        sign=1 if degrees>0 else -1
        end=time.monotonic()+abs(target)/rate*2+6
        while sign*(self.yaw_total-start)<abs(target):
            if time.monotonic()>end: raise RuntimeError('Rotation timeout')
            self.tick(0,sign*rate)
        self.settle()
        print(f'Odom rotation: {math.degrees(self.yaw_total-start):.2f} deg')


def run(description, operation):
    print(description)
    print('No obstacle avoidance. Use a clear test area, a physical motor cutoff, and direct supervision.')
    if input('Type START to confirm the area is clear and cutoff is ready: ').strip()!='START':
        print('Cancelled'); return
    def interrupt(*_):
        raise KeyboardInterrupt
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT,interrupt)
    signal.signal(signal.SIGTERM,interrupt)
    robot=None
    try:
        robot=TestRobot(); robot.ready(); operation(robot)
    except (KeyboardInterrupt, RuntimeError) as e:
        print(f'Test aborted: {e or "interrupted"}')
        raise SystemExit(1)
    finally:
        if robot is not None:
            try: robot.stop()
            finally: robot.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
