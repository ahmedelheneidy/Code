#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import numpy as np
import cv2
from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from std_msgs.msg import Header
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Odometry, Path
import tf2_ros

# Workaround for python_orb_slam3 expecting cv2.Mat
import numpy as _np
if not hasattr(cv2, 'Mat'):
    cv2.Mat = _np.ndarray
from python_orb_slam3 import ORBExtractor

class ORBMapNode(Node):
    def __init__(self):
        super().__init__('orb_map_node')
        # Camera intrinsics (should match your camera)
        self.declare_parameter('fx', 525.0)
        self.declare_parameter('fy', 525.0)
        self.declare_parameter('cx', 319.5)
        self.declare_parameter('cy', 239.5)
        self.fx = self.get_parameter('fx').value
        self.fy = self.get_parameter('fy').value
        self.cx = self.get_parameter('cx').value
        self.cy = self.get_parameter('cy').value
        self.K = np.array([[self.fx, 0, self.cx], [0, self.fy, self.cy], [0,0,1]])

        # ORB feature extractor
        self.orb = ORBExtractor()
        self.bf = cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=True)
        self.bridge = CvBridge()

        # Publishers
        self.map_pub = self.create_publisher(Image, '/orb/map_image', 10)
        self.pose_pub = self.create_publisher(PoseStamped, '/orb/camera_pose', 10)
        self.odom_pub = self.create_publisher(Odometry, '/orb/odom', 10)
        self.path_pub = self.create_publisher(Path, '/orb/path', 10)
        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)

        # State
        self.prev_frame = None
        self.prev_kp = None
        self.prev_des = None
        self.T_cumulative = np.eye(4)
        
        # Path message
        self.path = Path()
        self.path.header.frame_id = 'world'

        self.create_subscription(Image, '/camera/image_raw', self.image_cb, 10)

    def image_cb(self, msg: Image):
        frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

        # First frame: just detect
        if self.prev_frame is None:
            self.prev_frame = gray
            self.prev_kp, self.prev_des = self.orb.detectAndCompute(gray)
            return

        # Detect on current frame
        kp2, des2 = self.orb.detectAndCompute(gray)
        if self.prev_des is None or des2 is None:
            self.prev_frame, self.prev_kp, self.prev_des = gray, kp2, des2
            return

        # Match descriptors
        matches = self.bf.match(self.prev_des, des2)
        matches = sorted(matches, key=lambda m: m.distance)
        # Draw and publish map image
        map_img = cv2.drawMatches(self.prev_frame, self.prev_kp, gray, kp2, matches[:50], None)
        map_msg = self.bridge.cv2_to_imgmsg(map_img, 'bgr8')
        self.map_pub.publish(map_msg)

        # Extract matched points
        pts1 = np.float32([self.prev_kp[m.queryIdx].pt for m in matches])
        pts2 = np.float32([kp2[m.trainIdx].pt for m in matches])

        # Compute Essential matrix and recover pose
        E, mask = cv2.findEssentialMat(pts2, pts1, cameraMatrix=self.K, method=cv2.RANSAC, prob=0.999, threshold=1.0)
        if E is None:
            self.prev_frame, self.prev_kp, self.prev_des = gray, kp2, des2
            return
        _, R, t, mask_pose = cv2.recoverPose(E, pts2, pts1, cameraMatrix=self.K)

        # Build transformation & accumulate
        T = np.eye(4)
        T[0:3, 0:3] = R
        T[0:3, 3] = t.ravel()
        self.T_cumulative = self.T_cumulative @ np.linalg.inv(T)

        # Extract world->camera
        Rwc = self.T_cumulative[0:3, 0:3]
        twc = self.T_cumulative[0:3, 3]

        # Publish PoseStamped
        pose = PoseStamped()
        pose.header = Header()
        pose.header.stamp = msg.header.stamp
        pose.header.frame_id = 'world'
        pose.pose.position.x = float(twc[0])
        pose.pose.position.y = float(twc[1])
        pose.pose.position.z = float(twc[2])
        # convert Rwc to quaternion
        quat = cv2.RQDecomp3x3(Rwc)[0]  # use OpenCV or tf if available
        # here we'll approximate via cv2.Rodrigues
        rvec, _ = cv2.Rodrigues(Rwc)
        angle = np.linalg.norm(rvec)
        axis = rvec.flatten() / angle if angle != 0 else np.array([0,0,1])
        qw = np.cos(angle/2)
        qxyz = axis * np.sin(angle/2)
        pose.pose.orientation.x = float(qxyz[0])
        pose.pose.orientation.y = float(qxyz[1])
        pose.pose.orientation.z = float(qxyz[2])
        pose.pose.orientation.w = float(qw)
        self.pose_pub.publish(pose)

        # Publish Odometry
        odom = Odometry()
        odom.header = pose.header
        odom.child_frame_id = 'camera'
        odom.pose.pose = pose.pose
        self.odom_pub.publish(odom)

        # Update and publish Path
        self.path.header.stamp = msg.header.stamp
        self.path.poses.append(pose)
        self.path_pub.publish(self.path)

        # Broadcast TF
        tf = TransformStamped()
        tf.header = pose.header
        tf.child_frame_id = 'camera'
        tf.transform.translation.x = pose.pose.position.x
        tf.transform.translation.y = pose.pose.position.y
        tf.transform.translation.z = pose.pose.position.z
        tf.transform.rotation = pose.pose.orientation
        self.tf_broadcaster.sendTransform(tf)

        # Slide window
        self.prev_frame, self.prev_kp, self.prev_des = gray, kp2, des2

    def destroy_node(self):
        super().destroy_node()


def main():
    rclpy.init()
    node = ORBMapNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
