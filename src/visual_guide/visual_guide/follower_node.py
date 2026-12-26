"""ROS 2: камера → OpenCV → YOLO → контроллер → /cmd_vel."""
import math
import threading
import cv2
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from sensor_msgs.msg import Image, LaserScan
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from std_srvs.srv import Trigger
from cv_bridge import CvBridge
from ultralytics import YOLO
from .control import Controller, Config, target_from_box, summarize_scan


class Follower(Node):
    def __init__(self):
        super().__init__('visual_guide')
        self.declare_parameter('weights', 'yolov8n.pt')
        self.declare_parameter('device', 'cpu')
        self.declare_parameter('confidence', 0.5)
        self.declare_parameter('hfov', 1.5708)
        self.declare_parameter('person_height', 1.70)
        self.declare_parameter('desired_distance', 2.3)
        self.declare_parameter('image_timeout', 1.5)
        self.declare_parameter('sensor_timeout', 0.75)
        self.declare_parameter('display', False)
        self.declare_parameter('test_hide_target', False)
        self.p = lambda key: self.get_parameter(key).value
        self.controller = Controller(Config(desired_distance=float(self.p('desired_distance'))))
        self.bridge = CvBridge()
        self.cv_pub = self.create_publisher(Image, '/camera/annotated', 2)
        self.vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.state_pub = self.create_publisher(String, '/guide/state', latched)
        self.error_pub = self.create_publisher(String, '/guide/error', latched)
        self.reset_srv = self.create_service(Trigger, '/guide/reset', self.reset_controller)
        self.lock = threading.Lock()
        self.pending = None
        self.target = None
        self.target_stamp = None
        self.scan = self.yaw = None
        self.scan_stamp = self.odom_stamp = None
        self.last_tick = None
        self.last_state = None
        self.last_error = None
        self.stop_event = threading.Event()
        self.model = YOLO(self.p('weights'))
        self.person_ids = [int(k) for k,v in self.model.names.items() if v == 'person']
        if not self.person_ids:
            raise RuntimeError('No person class in the selected model')
        self.create_subscription(Image, '/camera/image_raw', self.on_image, qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
        self.create_timer(0.1, self.control_tick)
        self.worker = threading.Thread(target=self.inference_loop, daemon=True)
        self.worker.start()
        self.get_logger().info('Camera /camera/image_raw; target=person; lidar /scan; output /cmd_vel')

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def on_image(self, msg):
        # Оставляем только последний кадр; очереди старых изображений нет.
        with self.lock:
            self.pending = (msg, self.now())

    def on_scan(self, msg):
        self.scan = summarize_scan(msg.ranges, msg.angle_min, msg.angle_increment,
                                   msg.range_min, msg.range_max)
        self.scan_stamp = self.now()

    def on_odom(self, msg):
        q = msg.pose.pose.orientation
        self.yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        self.odom_stamp = self.now()

    def inference_loop(self):
        previous_center = None
        while not self.stop_event.is_set():
            with self.lock:
                pending, self.pending = self.pending, None
            if pending is None:
                self.stop_event.wait(0.02)
                continue
            msg, timestamp = pending
            try:
                frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
                h, w = frame.shape[:2]
                confidence_threshold = max(0.5, float(self.p('confidence')))
                result = self.model.predict(frame, conf=confidence_threshold,
                                            classes=self.person_ids,
                                            device=self.p('device'),
                                            imgsz=640, verbose=False)[0]
                candidates = []
                for box in result.boxes:
                    conf = float(box.conf.item())
                    if conf <= confidence_threshold:
                        continue
                    coords = tuple(map(float, box.xyxy[0].tolist()))
                    target = target_from_box(coords,w,h,conf,float(self.p('hfov')),
                                             float(self.p('person_height')))
                    if target is None:
                        continue
                    cx = (coords[0]+coords[2])/2/w
                    candidates.append((target, coords, cx))
                selected = None
                if candidates and not self.p('test_hide_target'):
                    # При нескольких людях стараемся сохранить прежнюю цель.
                    if previous_center is None:
                        selected=max(candidates,key=lambda item:item[0].confidence)
                    else:
                        selected=min(candidates,key=lambda item:abs(item[2]-previous_center))
                    target, coords, previous_center = selected
                    x1,y1,x2,y2 = map(int,coords)
                    cv2.rectangle(frame,(x1,y1),(x2,y2),(0,220,70),2)
                    cv2.circle(frame,((x1+x2)//2,(y1+y2)//2),4,(0,220,70),-1)
                    cv2.putText(frame,f'person {target.confidence:.2f} ~{target.distance:.2f}m',
                                (x1,max(20,y1-6)),cv2.FONT_HERSHEY_SIMPLEX,
                                .55,(0,220,70),2)
                else:
                    target = None
                with self.lock:
                    self.target, self.target_stamp = target, timestamp
                cv2.line(frame,(w//2,0),(w//2,h),(255,255,255),1)
                if self.p('test_hide_target'):
                    cv2.putText(frame,'TEST: target hidden',(10,h-14),cv2.FONT_HERSHEY_SIMPLEX,.6,(0,180,255),2)
                cv2.rectangle(frame,(0,0),(w,32),(25,25,25),-1)
                cv2.putText(frame,self.controller.state,(10,23),
                            cv2.FONT_HERSHEY_SIMPLEX,.65,(255,255,255),2)
                if self.stop_event.is_set():
                    break
                annotated=self.bridge.cv2_to_imgmsg(frame,encoding='bgr8')
                annotated.header=msg.header
                self.cv_pub.publish(annotated)
                if self.p('display'):
                    cv2.imshow('Visual guide - camera',frame)
                    cv2.waitKey(1)
            except Exception as exc:
                with self.lock:
                    self.target = None
                    self.target_stamp = None
                if not self.stop_event.is_set():
                    self.get_logger().error(f'Inference failed: {exc}')
        if self.p('display'):
            cv2.destroyAllWindows()

    def reset_controller(self, request, response):
        self.controller.reset()
        self.last_error = None
        self.error_pub.publish(String(data=''))
        response.success=True
        response.message='Controller reset'
        return response

    def control_tick(self):
        now=self.now()
        dt=0.1 if self.last_tick is None else now-self.last_tick
        self.last_tick=now
        with self.lock:
            target, image_stamp=self.target,self.target_stamp
        def fresh(stamp,timeout):
            return stamp is not None and 0 <= now-stamp <= timeout
        ready=(fresh(image_stamp,float(self.p('image_timeout'))) and
               fresh(self.scan_stamp,float(self.p('sensor_timeout'))) and
               fresh(self.odom_stamp,float(self.p('sensor_timeout'))))
        cmd=self.controller.step(target,self.scan,self.yaw,now,dt,ready)
        twist=Twist()
        twist.linear.x=float(cmd.v)
        twist.angular.z=float(cmd.w)
        self.vel_pub.publish(twist)
        self.state_pub.publish(String(data=cmd.state))
        if cmd.state != self.last_state:
            self.get_logger().info(f'State: {cmd.state}')
            self.last_state=cmd.state
        if cmd.error and cmd.error != self.last_error:
            self.error_pub.publish(String(data=cmd.error))
            self.get_logger().error(cmd.error)
            self.last_error=cmd.error

    def close(self):
        self.stop_event.set()
        if rclpy.ok():
            self.vel_pub.publish(Twist())
        self.worker.join(timeout=3)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node=Follower()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
