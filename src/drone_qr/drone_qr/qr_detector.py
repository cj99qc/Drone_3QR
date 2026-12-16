import json
from collections import deque

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from nav_msgs.msg import Odometry
from pyzbar.pyzbar import decode, ZBarSymbol
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CameraInfo
from std_msgs.msg import String
from .coordinate_transform import pixel_to_world, qr_center

IDS = {'BOX_A1','BOX_B2','BOX_C3'}
ORANGE = (0,140,255)


def stamp(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def read_codes(frame):
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    for code in decode(gray, symbols=[ZBarSymbol.QRCODE]):
        name = code.data.decode('ascii','ignore')
        if name in IDS and len(code.polygon)==4:
            yield name, np.array([(p.x,p.y) for p in code.polygon],np.int32)


class QRDetector(Node):
    def __init__(self):
        super().__init__('qr_detector')
        cv2.setNumThreads(1)
        self.bridge = CvBridge()
        self.history = deque(maxlen=100)
        self.k = None
        self.last = {}
        self.required = self.declare_parameter('confirm_frames',5).value
        self.create_subscription(Image,'/x3/down_camera/image',self.image,qos_profile_sensor_data)
        self.create_subscription(CameraInfo,'/x3/down_camera/camera_info',self.info,qos_profile_sensor_data)
        self.create_subscription(Odometry,'/model/x3/odometry',self.history.append,10)
        self.debug = self.create_publisher(Image,'/qr/debug_image',2)
        self.frames = self.create_publisher(String,'/qr/frame',5)

    def info(self,msg):
        k = np.asarray(msg.k).reshape(3,3)
        self.k = k if np.isfinite(k).all() and min(k[0,0],k[1,1])>0 and k[2,2]==1 else None

    def image(self,msg):
        t = stamp(msg)
        odom = min(self.history,key=lambda m:abs(stamp(m)-t),default=None)
        if self.k is None or odom is None or abs(stamp(odom)-t)>.1:
            self.last.clear()
            return
        pose = odom.pose.pose
        p,q = pose.position,pose.orientation
        frame = self.bridge.imgmsg_to_cv2(msg,'bgr8').copy()
        current = {}
        for name,poly in read_codes(frame):
            uv = qr_center(poly)
            try:
                xy = pixel_to_world(*uv,self.k,(p.x,p.y,p.z),(q.x,q.y,q.z,q.w))[:2]
            except ValueError:
                continue
            prev = self.last.get(name)
            count = 1
            if prev and 0<t-prev['t']<.15 and np.linalg.norm(xy-prev['xy'])<.15:
                count += prev['count']
            current[name] = dict(t=t,xy=xy.tolist(),count=count)
            cv2.polylines(frame,[poly],True,ORANGE,3)
            cv2.circle(frame,tuple(map(int,uv)),4,ORANGE,-1)
            label = f'{name} ({xy[0]:.2f},{xy[1]:.2f}) {min(count,self.required)}/{self.required}'
            cv2.putText(frame,label,(8,30*len(current)),0,.65,ORANGE,2)
        self.last = current
        self.frames.publish(String(data=json.dumps(dict(t=t,codes=current))))
        if self.debug.get_subscription_count():
            cv2.putText(frame,'TRACKING' if current else 'SEARCHING',(8,465),0,.6,ORANGE,2)
            out = self.bridge.cv2_to_imgmsg(frame,'bgr8')
            out.header = msg.header
            self.debug.publish(out)


def main():
    rclpy.init()
    node = QRDetector()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
