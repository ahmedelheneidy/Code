#!/usr/bin/env python3
import sys
import numpy as np
import cv2
from PyQt5 import QtWidgets, QtCore, QtGui
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String, Bool, Int32
from geometry_msgs.msg import Twist, PoseStamped
from nav_msgs.msg import Path
from cv_bridge import CvBridge
from threading import Thread, Event

# Workaround for python_orb_slam3 expecting cv2.Mat
if not hasattr(cv2, 'Mat'):
    cv2.Mat = np.ndarray
from python_orb_slam3 import ORBExtractor

class ROSInterface(Node):
    def __init__(self):
        super().__init__('gui_interface')
        self.bridge = CvBridge()
        # callback placeholders
        self.raw_image_callback_fn = lambda img: None
        self.map_image_callback_fn = lambda img: None
        self.pose_callback_fn = lambda pose: None
        self.path_callback_fn = lambda path: None
        self.map2d_callback_fn = lambda path: None
        self.distance_callback_fn = lambda d: None

        # subscriptions
        self.create_subscription(Image, '/camera/image_raw', self._on_raw_image, 5)
        self.create_subscription(Image, '/orb/map_image', self._on_map_image, 5)
        self.create_subscription(PoseStamped, '/orb/camera_pose', self._on_pose, 5)
        self.create_subscription(Path, '/orb/path', self._on_path, 5)
        self.create_subscription(Int32, '/ultrasonic_distance', self._on_distance, 5)

        # publishers
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 5)
        self.arm_servo_pub = self.create_publisher(Int32, '/arm_servo', 5)
        self.uv_led_pub = self.create_publisher(Bool, '/uv_led', 5)
        self.ultra_servo_pub = self.create_publisher(String, '/ultrasonic_servo_cmd', 5)
        self.ultra_ping_pub = self.create_publisher(String, '/ultrasonic_ping', 5)
        self.disinfect_cmd_pub = self.create_publisher(String, '/disinfect_cmd', 5)

    # image callbacks
    def _on_raw_image(self, msg):
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
            self.raw_image_callback_fn(frame)
        except Exception as e:
            self.get_logger().error(f"Raw image conversion failed: {e}")

    def _on_map_image(self, msg):
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
            self.map_image_callback_fn(frame)
        except Exception as e:
            self.get_logger().error(f"Map image conversion failed: {e}")

    def _on_pose(self, msg: PoseStamped):
        self.pose_callback_fn(msg)

    def _on_path(self, msg: Path):
        self.path_callback_fn(msg)
        self.map2d_callback_fn(msg)

    def _on_distance(self, msg: Int32):
        self.distance_callback_fn(msg.data)

    # high-level path command
    def publish_disinfect_cmd(self, a_world, b_world):
        msg = String()
        msg.data = f"{a_world[0]},{a_world[1]}|{b_world[0]},{b_world[1]}"
        self.disinfect_cmd_pub.publish(msg)
        self.get_logger().info(f"Published path goal: {msg.data}")

class SLAMMapTab(QtWidgets.QWidget):
    def __init__(self, ros_interface):
        super().__init__()
        self.ros = ros_interface
        layout = QtWidgets.QVBoxLayout()
        images_layout = QtWidgets.QHBoxLayout()

        # live camera
        self.label_camera = QtWidgets.QLabel()
        self.label_camera.setFixedSize(460, 360)
        self.label_camera.setAlignment(QtCore.Qt.AlignCenter)
        self.label_camera.setStyleSheet("background: black;")
        images_layout.addWidget(self.label_camera)

        # ORB SLAM map image
        self.label_map = QtWidgets.QLabel()
        self.label_map.setFixedSize(460, 360)
        self.label_map.setAlignment(QtCore.Qt.AlignCenter)
        self.label_map.setStyleSheet("background: black;")
        images_layout.addWidget(self.label_map)

        layout.addLayout(images_layout)
        self.pose_label = QtWidgets.QLabel("Pose: x=0.00 y=0.00 z=0.00")
        layout.addWidget(self.pose_label)
        self.setLayout(layout)

        # connect callbacks
        ros_interface.raw_image_callback_fn = self.update_camera_image
        ros_interface.map_image_callback_fn = self.update_map_image
        ros_interface.pose_callback_fn = self.update_pose
        ros_interface.path_callback_fn = lambda _: None

    def update_camera_image(self, frame):
        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        h, w, ch = rgb.shape
        qimg = QtGui.QImage(rgb.data, w, h, ch*w, QtGui.QImage.Format_RGB888)
        pix = QtGui.QPixmap.fromImage(qimg).scaled(
            self.label_camera.size(), QtCore.Qt.KeepAspectRatio)
        self.label_camera.setPixmap(pix)

    def update_map_image(self, frame):
        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        h, w, ch = rgb.shape
        qimg = QtGui.QImage(rgb.data, w, h, ch*w, QtGui.QImage.Format_RGB888)
        pix = QtGui.QPixmap.fromImage(qimg).scaled(
            self.label_map.size(), QtCore.Qt.KeepAspectRatio)
        self.label_map.setPixmap(pix)

    def update_pose(self, pose_msg: PoseStamped):
        x, y, z = pose_msg.pose.position.x, pose_msg.pose.position.y, pose_msg.pose.position.z
        self.pose_label.setText(f"Pose: x={x:.2f} y={y:.2f} z={z:.2f}")

class Map2DTab(QtWidgets.QWidget):
    def __init__(self, ros_interface):
        super().__init__()
        self.ros = ros_interface
        self.map_size = QtCore.QSize(500, 500)
        layout = QtWidgets.QVBoxLayout()
        self.map_label = QtWidgets.QLabel()
        self.map_label.setFixedSize(self.map_size)
        self.map_label.setAlignment(QtCore.Qt.AlignCenter)
        layout.addWidget(self.map_label)
        self.setLayout(layout)

        self.scale = 50  # pixels per meter
        self.trajectory = []
        ros_interface.map2d_callback_fn = self.update_map

    def update_map(self, path_msg: Path):
        self.trajectory = [(pose.pose.position.x, pose.pose.position.y)
                           for pose in path_msg.poses]
        pixmap = QtGui.QPixmap(self.map_size)
        pixmap.fill(QtCore.Qt.white)
        painter = QtGui.QPainter(pixmap)
        # axes
        pen_axis = QtGui.QPen(QtCore.Qt.gray, 1)
        painter.setPen(pen_axis)
        w, h = self.map_size.width(), self.map_size.height()
        painter.drawLine(0, h//2, w, h//2)
        painter.drawLine(w//2, 0, w//2, h)
        # trajectory
        if len(self.trajectory) > 1:
            poly = QtGui.QPolygonF()
            for x, y in self.trajectory:
                px = w//2 + int(x * self.scale)
                py = h//2 - int(y * self.scale)
                poly.append(QtCore.QPointF(px, py))
            pen_traj = QtGui.QPen(QtCore.Qt.blue, 2)
            painter.setPen(pen_traj)
            painter.drawPolyline(poly)
            # current pos
            pen_curr = QtGui.QPen(QtCore.Qt.red, 4)
            painter.setPen(pen_curr)
            painter.drawPoint(poly[-1])
        painter.end()
        self.map_label.setPixmap(pixmap)

class ManualControlTab(QtWidgets.QWidget):
    def __init__(self, ros_interface):
        super().__init__()
        self.ros = ros_interface
        self.cmd_vel_event = Event()
        self.cmd_vel_timer = QtCore.QTimer()
        self.cmd_vel_timer.timeout.connect(self.send_last_twist)
        self.last_twist = Twist()

        layout = QtWidgets.QVBoxLayout()
        # motion
        motion_group = QtWidgets.QGroupBox("Chassis Motion Control")
        motion_layout = QtWidgets.QGridLayout()
        self.btn_forward = QtWidgets.QPushButton("↑")
        self.btn_backward = QtWidgets.QPushButton("↓")
        self.btn_left = QtWidgets.QPushButton("←")
        self.btn_right = QtWidgets.QPushButton("→")
        self.btn_rotate_left = QtWidgets.QPushButton("⟲")
        self.btn_rotate_right = QtWidgets.QPushButton("⟳")
        self.btn_stop = QtWidgets.QPushButton("STOP")
        for btn, pos in [
            (self.btn_forward,(0,1)), (self.btn_left,(1,0)),
            (self.btn_right,(1,2)), (self.btn_backward,(2,1)),
            (self.btn_rotate_left,(3,0)), (self.btn_stop,(3,1)),
            (self.btn_rotate_right,(3,2))]:
            motion_layout.addWidget(btn, *pos)
        motion_group.setLayout(motion_layout)
        layout.addWidget(motion_group)
        # arm servo
        arm_group = QtWidgets.QGroupBox("Arm Servo Control")
        arm_layout = QtWidgets.QHBoxLayout()
        self.servo_slider = QtWidgets.QSlider(QtCore.Qt.Horizontal)
        self.servo_slider.setRange(0,180)
        self.servo_slider.setValue(90)
        self.servo_label = QtWidgets.QLabel("Angle: 90°")
        arm_layout.addWidget(self.servo_slider)
        arm_layout.addWidget(self.servo_label)
        arm_group.setLayout(arm_layout)
        layout.addWidget(arm_group)
        # uv led
        uv_group = QtWidgets.QGroupBox("UV LED Control")
        uv_layout = QtWidgets.QHBoxLayout()
        self.uv_toggle = QtWidgets.QPushButton("Toggle UV LED")
        uv_layout.addWidget(self.uv_toggle)
        uv_group.setLayout(uv_layout)
        layout.addWidget(uv_group)
        # ultrasonic
        ultra_group = QtWidgets.QGroupBox("Ultrasonic Servo")
        ultra_layout = QtWidgets.QHBoxLayout()
        self.btn_ultra_left = QtWidgets.QPushButton("Look Left")
        self.btn_ultra_forward = QtWidgets.QPushButton("Look Forward")
        self.btn_ultra_right = QtWidgets.QPushButton("Look Right")
        self.btn_ping = QtWidgets.QPushButton("Ping")
        for btn in [self.btn_ultra_left, self.btn_ultra_forward, self.btn_ultra_right, self.btn_ping]:
            ultra_layout.addWidget(btn)
        ultra_group.setLayout(ultra_layout)
        layout.addWidget(ultra_group)
        # disinfect
        disinfect_group = QtWidgets.QGroupBox("Disinfection Control")
        disinfect_layout = QtWidgets.QHBoxLayout()
        self.btn_start_disinfect = QtWidgets.QPushButton("Start Disinfection")
        self.btn_abort_disinfect = QtWidgets.QPushButton("Abort")
        disinfect_layout.addWidget(self.btn_start_disinfect)
        disinfect_layout.addWidget(self.btn_abort_disinfect)
        disinfect_group.setLayout(disinfect_layout)
        layout.addWidget(disinfect_group)
        # distance
        self.ultra_label = QtWidgets.QLabel("Ultrasonic: -- cm")
        layout.addWidget(self.ultra_label)
        self.setLayout(layout)

        # signals
        self.servo_slider.valueChanged.connect(self.send_servo_angle)
        self.uv_toggle.clicked.connect(self.toggle_uv_led)
        self.btn_ultra_left.clicked.connect(lambda: self.send_ultrasonic_servo("L"))
        self.btn_ultrasonic_ping = self.btn_ping.clicked.connect(self.send_ultrasonic_ping)  # fix naming
        self.btn_start_disinfect.clicked.connect(lambda: self.send_disinfect_cmd("start"))
        self.btn_abort_disinfect.clicked.connect(lambda: self.send_disinfect_cmd("abort"))
        # movement
        movements = [
            (self.btn_forward,0.5,0,0), (self.btn_backward,-0.5,0,0),
            (self.btn_left,0,0.5,0), (self.btn_right,0,-0.5,0),
            (self.btn_rotate_left,0,0,0.5), (self.btn_rotate_right,0,0,-0.5)
        ]
        for btn, x, y, z in movements:
            btn.pressed.connect(lambda x=x, y=y, z=z: self.start_twist(x, y, z))
            btn.released.connect(self.stop_twist)
        self.btn_stop.clicked.connect(self.stop_twist)
        self.ros.distance_callback_fn = self.update_distance_label

    def start_twist(self, x, y, z):
        self.last_twist.linear.x, self.last_twist.linear.y, self.last_twist.angular.z = float(x), float(y), float(z)
        self.cmd_vel_event.set(); self.cmd_vel_timer.start(100)
    def stop_twist(self):
        self.last_twist = Twist(); self.cmd_vel_event.clear(); self.cmd_vel_timer.stop(); self.ros.cmd_vel_pub.publish(self.last_twist)
    def send_last_twist(self):
        if self.cmd_vel_event.is_set(): self.ros.cmd_vel_pub.publish(self.last_twist)
    def send_servo_angle(self):
        val = self.servo_slider.value(); self.servo_label.setText(f"Angle: {val}°"); msg = Int32(); msg.data = val; self.ros.arm_servo_pub.publish(msg)
    def toggle_uv_led(self):
        msg = Bool(); msg.data = True; self.ros.uv_led_pub.publish(msg)
    def send_ultrasonic_servo(self, d):
        msg = String(); msg.data = d; self.ros.ultra_servo_pub.publish(msg)
    def send_ultrasonic_ping(self):
        msg = String(); msg.data = "ping"; self.ros.ultra_ping_pub.publish(msg)
    def send_disinfect_cmd(self, c):
        msg = String(); msg.data = c; self.ros.disinfect_cmd_pub.publish(msg)
    def update_distance_label(self, d):
        self.ultra_label.setText(f"Ultrasonic: {d} cm")

class MainWindow(QtWidgets.QMainWindow):
    def __init__(self, ros_node):
        super().__init__()
        self.setWindowTitle("UV Disinfection Robot Control")
        tabs = QtWidgets.QTabWidget()
        tabs.addTab(ManualControlTab(ros_node),"Manual Control")
        tabs.addTab(SLAMMapTab(ros_node),"SLAM Map & Camera")
        tabs.addTab(Map2DTab(ros_node),"2D Map")
        self.setCentralWidget(tabs)


def ros_thread():
    rclpy.init()
    node = ROSInterface()
    app = QtWidgets.QApplication(sys.argv)
    window = MainWindow(node)
    window.show()
    thread = Thread(target=rclpy.spin, args=(node,), daemon=True)
    thread.start()
    sys.exit(app.exec_())

if __name__ == '__main__':
    ros_thread()
