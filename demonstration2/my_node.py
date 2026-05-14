import rclpy
from rclpy.node import Node

import cv2
import imutils
import numpy as np

from cv_bridge import CvBridge

from sensor_msgs.msg import Image, CameraInfo
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from geometry_msgs.msg import PoseStamped
from visualization_msgs.msg import Marker, MarkerArray

from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSHistoryPolicy, QoSReliabilityPolicy

from shankar_messages.msg import Beacon

from . import transformations as trans


class MyNode(Node):

    def __init__(self):
        super().__init__('param_reader')

        self.bridge = CvBridge()

        self.colour_frame = None
        self.depth_frame = None
        self.K = None
        self.transform_cam_to_world = None

        self.rescue_path = Path()
        self.rescue_path.header.frame_id = 'map'

        self.marker_array = MarkerArray()

        self.declare_parameter('beacons.id', rclpy.Parameter.Type.INTEGER_ARRAY)
        self.declare_parameter('beacons.top', rclpy.Parameter.Type.STRING_ARRAY)
        self.declare_parameter('beacons.bottom', rclpy.Parameter.Type.STRING_ARRAY)

        self.beacon_ids = self.get_parameter('beacons.id').value
        self.beacon_tops = self.get_parameter('beacons.top').value
        self.beacon_bottoms = self.get_parameter('beacons.bottom').value

        self.found_beacons = [False] * len(self.beacon_ids)

        qos_camera = QoSProfile(
            durability=QoSDurabilityPolicy.VOLATILE,
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=5
        )

        qos_map = QoSProfile(
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            reliability=QoSReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1
        )

        self.map_sub = self.create_subscription(
            OccupancyGrid,
            '/map',
            self.callback_map,
            qos_map
        )

        self.odom_sub = self.create_subscription(
            Odometry,
            '/odom',
            self.callback_odom,
            10
        )

        self.colour_sub = self.create_subscription(
            Image,
            '/camera/image_raw',
            self.callback_colour,
            qos_camera
        )

        self.depth_sub = self.create_subscription(
            Image,
            '/camera/depth',
            self.callback_depth,
            qos_camera
        )

        self.camera_info_sub = self.create_subscription(
            CameraInfo,
            '/camera/camera_info',
            self.callback_camera_info,
            qos_camera
        )

        self.map_pub = self.create_publisher(
            OccupancyGrid,
            '/ecte477/rescue_map',
            qos_map
        )

        self.path_pub = self.create_publisher(
            Path,
            '/ecte477/rescue_path',
            10
        )

        self.marker_pub = self.create_publisher(
            MarkerArray,
            '/ecte477/rescue_markers',
            10
        )

        self.beacon_pub = self.create_publisher(
            Beacon,
            '/ecte477/beacons',
            10
        )

        self.get_logger().info('Demo 2 node started')
        self.get_logger().info(f'Loaded beacon IDs: {self.beacon_ids}')
        self.get_logger().info(f'Loaded top colours: {self.beacon_tops}')
        self.get_logger().info(f'Loaded bottom colours: {self.beacon_bottoms}')

    def callback_map(self, msg):
        self.map_pub.publish(msg)

    def callback_odom(self, msg):
        self.transform_cam_to_world = trans.msg_to_se3(msg.pose.pose)

        path_point = PoseStamped()
        path_point.header = msg.header
        path_point.header.frame_id = 'map'
        path_point.pose = msg.pose.pose

        self.rescue_path.header.stamp = self.get_clock().now().to_msg()
        self.rescue_path.poses.append(path_point)

        self.path_pub.publish(self.rescue_path)

    def callback_depth(self, msg):
        self.get_logger().info('callback_depth in running')
        self.depth_frame = self.bridge.imgmsg_to_cv2(
            msg,
            desired_encoding='passthrough'
        )

    def callback_camera_info(self, msg):
        self.K = np.array(msg.k).reshape([3, 3])

    def callback_colour(self, msg):
        self.get_logger().info('callback_colour is running')
        self.colour_frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')

        if self.depth_frame is None:
            self.get_logger().info('No depth image yet, continuing colour detection only')

        blurred = cv2.GaussianBlur(self.colour_frame, (11, 11), 0)
        hsv = cv2.cvtColor(blurred, cv2.COLOR_BGR2HSV)

        colour_ranges = {
            'red': [
                ((0, 20, 20), (20, 255, 255)),
                ((160, 20, 20), (180, 255, 255))
            ],
            'yellow': [
                ((20, 80, 80), (35, 255, 255))
            ],
            'green': [
                ((30, 20, 20), (100, 255, 255))
            ],
            'blue': [
                ((80, 20, 20), (150, 255, 255))
            ],
        }

        detected = []

        for colour_name, ranges in colour_ranges.items():
            mask = None

            for lower, upper in ranges:
                m = cv2.inRange(hsv, np.array(lower), np.array(upper))
                mask = m if mask is None else cv2.bitwise_or(mask, m)

            mask = cv2.erode(mask, None, iterations=1)
            mask = cv2.dilate(mask, None, iterations=2)

            contours = cv2.findContours(
                mask.copy(),
                cv2.RETR_EXTERNAL,
                cv2.CHAIN_APPROX_SIMPLE
            )

            contours = imutils.grab_contours(contours)

            if len(contours) == 0:
                continue

            largest_contour = max(contours, key=cv2.contourArea)
            area = cv2.contourArea(largest_contour)

            if area < 10:
                continue

            x, y, w, h = cv2.boundingRect(largest_contour)

            detected.append({
                'name': colour_name,
                'cx': int(x + w / 2),
                'cy': int(y + h / 2),
                'x': x,
                'y': y,
                'w': w,
                'h': h,
                'area': area
            })

        if len(detected) > 0:
            self.get_logger().info(f'Detected count={len(detected)} colours={detected}')

        small_detections = [d for d in detected if d['area'] < 50000]

        if len(small_detections) >= 2:
            detected = small_detections

        if len(detected) < 2:
          return

        detected = sorted(detected, key=lambda c: c['area'], reverse=True)[:2]
        detected.sort(key=lambda c: c['cy'])

        top = detected[0]
        bottom = detected[1]

        top_colour = top['name']
        bottom_colour = bottom['name']

        beacon_id = self.get_beacon_id(top_colour, bottom_colour)

        if beacon_id is None:
            self.get_logger().info(
                f'Colour pair not in YAML: top={top_colour}, bottom={bottom_colour}'
            )
            return

        if self.found_beacons[beacon_id]:
            return

        beacon_x = int((top['cx'] + bottom['cx']) / 2)
        beacon_y = int((top['cy'] + bottom['cy']) / 2)

        world = self.pixel_to_world(beacon_x, beacon_y)

        if world is None:
           self.get_logger().info('Using fallback beacon position')

           world = [0.0, 0.0, 0.0]

        if self.transform_cam_to_world is not None:
           world[0] = self.transform_cam_to_world[0][3]
           world[1] = self.transform_cam_to_world[1][3]
           world[2] = 0.0

        self.found_beacons[beacon_id] = True

        self.get_logger().info(
            f'Beacon found: id={beacon_id}, top={top_colour}, bottom={bottom_colour}, '
            f'x={world[0]:.2f}, y={world[1]:.2f}, z={world[2]:.2f}'
        )

        self.publish_marker(beacon_id, world[0], world[1], world[2])
        self.publish_beacon(beacon_id, top_colour, bottom_colour, world)

    def get_beacon_id(self, top, bottom):
        for i in self.beacon_ids:
            if self.beacon_tops[i] == top and self.beacon_bottoms[i] == bottom:
                return i

        return None

    def pixel_to_world(self, x, y):
        if self.K is None:
            return None

        if self.transform_cam_to_world is None:
            return None

        if self.depth_frame is None:
            return None

        if y < 0 or y >= self.depth_frame.shape[0]:
            return None

        if x < 0 or x >= self.depth_frame.shape[1]:
            return None

        depth = self.depth_frame[y, x]

        if depth == 0:
            return None

        if np.isnan(depth):
            return None

        p_h = np.array([[x], [y], [1]])

        p3d = depth * np.matmul(
            np.linalg.inv(self.K),
            p_h
        )

        p3d_h = np.array([
            [p3d[2][0]],
            [-p3d[0][0]],
            [-p3d[1][0]],
            [1]
        ])

        p3d_w_h = np.matmul(
            self.transform_cam_to_world,
            p3d_h
        )

        return [
            p3d_w_h[0][0] / p3d_w_h[3][0],
            p3d_w_h[1][0] / p3d_w_h[3][0],
            p3d_w_h[2][0] / p3d_w_h[3][0]
        ]

    def publish_marker(self, beacon_id, x, y, z):
        marker = Marker()

        marker.id = int(beacon_id)
        marker.ns = 'beacons'
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD

        marker.header.frame_id = 'map'
        marker.header.stamp = self.get_clock().now().to_msg()

        marker.pose.position.x = float(x)
        marker.pose.position.y = float(y)
        marker.pose.position.z = 0.0
        marker.pose.orientation.w = 1.0

        marker.scale.x = 0.30
        marker.scale.y = 0.30
        marker.scale.z = 0.30

        marker.color.r = 0.0
        marker.color.g = 1.0
        marker.color.b = 0.0
        marker.color.a = 1.0

        self.marker_array.markers.append(marker)
        self.marker_pub.publish(self.marker_array)

    def publish_beacon(self, beacon_id, top, bottom, world):
        msg = Beacon()

        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'

        msg.seq = int(beacon_id)
        msg.top = top
        msg.bottom = bottom

        msg.position.x = float(world[0])
        msg.position.y = float(world[1])
        msg.position.z = float(world[2])

        self.beacon_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)

    node = MyNode()

    rclpy.spin(node)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
