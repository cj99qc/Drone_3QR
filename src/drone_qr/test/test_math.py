import csv
import tempfile
import unittest
from pathlib import Path
import cv2
import numpy as np
from drone_qr.pid_controller import PID, SlewLimiter
from drone_qr.coordinate_transform import quaternion_matrix, pixel_to_world
from drone_qr.qr_detector import IDS, read_codes
from drone_qr.search_controller import Mission
from drone_qr.mission_logger import MissionLogger, GROUND_TRUTH


class Tests(unittest.TestCase):
    def test_repeated_clock_at_takeoff(self):
        from unittest.mock import Mock
        from nav_msgs.msg import Odometry
        from drone_qr.search_controller import Controller
        node = Mock()
        node.m = Mission()
        node.axes = [PID() for _ in range(3)]
        node.limiters = [SlewLimiter(1.) for _ in range(3)]
        node.last = None
        node.odom = Odometry()
        node.odom.pose.pose.orientation.w = 1.
        node.odom.pose.pose.position.z = .15
        node.count_publishers.return_value = 1
        node.cmd.get_subscription_count.return_value = 1
        node.enable.get_subscription_count.return_value = 1
        for ns in (300000000,300000000,400000000):
            node.get_clock().now().nanoseconds = ns
            node.odom.header.stamp.nanosec = ns
            node.frame = dict(t=ns*1e-9,codes={})
            Controller.step(node)
            self.assertEqual(node.m.state,'TAKEOFF')
        self.assertEqual(node.cmd.publish.call_count,2)
        self.assertGreater(node.cmd.publish.call_args.args[0].linear.z,0)
        node.enable.publish.assert_called_once()

    def test_textures(self):
        seen = set()
        for path in (Path(__file__).resolve().parents[1]/'models').rglob('*.png'):
            image = cv2.imread(str(path))
            self.assertEqual(image.shape,(512,512,3))
            self.assertTrue(np.all(image[:60]==255))
            for size in (512,200):
                codes = list(read_codes(cv2.resize(image,(size,size))))
                self.assertEqual(codes[0][0],path.stem[3:].upper())
                seen.add(codes[0][0])
        self.assertEqual(seen,IDS)

    def test_rotation(self):
        np.testing.assert_allclose(quaternion_matrix((0,0,1,1))@[1,0,0],[0,1,0],atol=1e-9)

    def test_ray(self):
        k = [[500,0,320],[0,500,240],[0,0,1]]
        np.testing.assert_allclose(pixel_to_world(420,190,k,(0,0,2.59),(0,0,0,1)),[.2,-.4,.51])
        for q in [(0,0,0,0),(0,1,0,1),(1,0,0,0)]:
            with self.assertRaises(ValueError):
                pixel_to_world(320,240,k,(0,0,2.5),q)

    def test_control(self):
        pid = PID(1,1,0,1,.5)
        self.assertEqual(pid.step(100,.1),1)
        self.assertEqual(pid.integral,0)
        self.assertAlmostEqual(pid.step(.2,.1),.22)
        self.assertAlmostEqual(SlewLimiter(1).step(1,.05),.05)

    def test_timeout_and_loss(self):
        for t,ready in [(181,True),(1,False)]:
            m = Mission()
            m.update(0,m.target,0,dict(codes={}),True)
            m.update(t,m.target,0,dict(codes={}),ready)
            self.assertEqual(m.state,'ERROR')

    def test_route_and_confirmation(self):
        m = Mission()
        def tick(t,name=None,n=0):
            codes = {name:dict(t=t,count=n,xy=[0,0])} if name else {}
            return m.update(t,m.target,0,dict(codes=codes),True)
        m.update(0, (0.3, 0.4, 0.15), 0, dict(codes={}), True)
        tick(.01)
        tick(.25)
        self.assertEqual(m.index,1)
        for i,name in enumerate(sorted(IDS)):
            t = 1+i*3
            tick(t,name,1)
            tick(t+.1,name,2)
            self.assertIsNone(tick(t+.5,name,5))
            self.assertIsNone(tick(t+1))
            self.assertIsNone(tick(t+1.1,name,4))
            self.assertEqual(tick(t+1.2,name,5)['id'],name)
            tick(t+1.3)
            tick(t+1.4)
            self.assertIsNone(tick(t+1.5,name,10))
            self.assertNotEqual(m.state,'CONFIRM')
        self.assertEqual(m.target, (0., 0., 2.5))
        self.assertEqual(m.state, 'RETURN_HOME')
        tick(10)
        self.assertEqual(m.target, (0., 0., 0.))
        for time, altitude in [(11, .09), (12, .09), (13, .06)]:
            m.update(time, (0, 0, altitude), 0, dict(codes={}), True)
            self.assertEqual(m.state, 'LANDING')
        m.update(13.6, (0, 0, .06), 0, dict(codes={}), True)
        self.assertEqual(m.state,'DONE')

    def test_csv(self):
        with tempfile.TemporaryDirectory() as root:
            log = MissionLogger(root)
            name = next(iter(IDS))
            x,y,z = GROUND_TRUTH[name]
            self.assertTrue(log.record(name,(x+.3,y+.3,z),1,2))
            with log.csv_path.open() as f:
                self.assertAlmostEqual(float(next(csv.DictReader(f))['horizontal_error']),.3*2**.5)

    def test_camera_callback(self):
        from types import SimpleNamespace
        from collections import deque
        from cv_bridge import CvBridge
        from nav_msgs.msg import Odometry
        from drone_qr.qr_detector import QRDetector
        import json
        frames = []
        images = []
        odom = Odometry()
        odom.pose.pose.position.z = 2.5
        odom.pose.pose.orientation.w = 1.
        node = SimpleNamespace(history=deque([odom]),last={},required=5,bridge=CvBridge(),
            k=np.array([[554,0,320],[0,554,240],[0,0,1]]),
            frames=SimpleNamespace(publish=frames.append),
            debug=SimpleNamespace(publish=images.append,get_subscription_count=lambda:1))
        path = next((Path(__file__).resolve().parents[1]/'models').rglob('qr_box_a1.png'))
        frame = np.full((480,640,3),160,np.uint8)
        frame[140:340,220:420] = cv2.resize(cv2.imread(str(path)),(200,200))
        for i,n in enumerate([1,2,0,1,2,3,4,5]):
            msg = node.bridge.cv2_to_imgmsg(frame if n else np.zeros_like(frame),'bgr8')
            msg.header.stamp.nanosec = i*67000000
            odom.header.stamp = msg.header.stamp
            QRDetector.image(node,msg)
            codes = json.loads(frames[-1].data)['codes']
            self.assertEqual(codes.get('BOX_A1',{}).get('count',0),n)
        self.assertLess(np.linalg.norm(codes['BOX_A1']['xy']),.02)
        out = node.bridge.imgmsg_to_cv2(images[-1],'bgr8')
        self.assertTrue(np.any(np.all(out==[0,140,255],axis=2)))
