
import sys
from PyQt5.QtWidgets import (
    QApplication, QWidget, QTabWidget, QVBoxLayout, QHBoxLayout,
    QPushButton, QLabel, QSlider, QMainWindow, QGridLayout, QCheckBox
)
from PyQt5.QtCore import Qt
import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32, Bool, String
from geometry_msgs.msg import Twist


class ROS2Publisher(Node):
    def __init__(self):
        super().__init__('manual_control_gui')
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.arm_pub = self.create_publisher(Int32, '/arm_servo', 10)
        self.uv_pub = self.create_publisher(Bool, '/uv_led', 10)
        self.ultra_servo_pub = self.create_publisher(String, '/ultrasonic_servo_cmd', 10)


class ManualControlTab(QWidget):
    def __init__(self, ros_node):
        super().__init__()
        self.ros_node = ros_node
        layout = QVBoxLayout()

        # Motion Controls
        motion_label = QLabel("Chassis Motion Control")
        grid = QGridLayout()
        self.forward = QPushButton("↑")
        self.backward = QPushButton("↓")
        self.left = QPushButton("←")
        self.right = QPushButton("→")
        self.rotate_left = QPushButton("⟲")
        self.rotate_right = QPushButton("⟳")

        grid.addWidget(self.forward, 0, 1)
        grid.addWidget(self.left, 1, 0)
        grid.addWidget(self.right, 1, 2)
        grid.addWidget(self.backward, 2, 1)
        grid.addWidget(self.rotate_left, 3, 0)
        grid.addWidget(self.rotate_right, 3, 2)

        layout.addWidget(motion_label)
        layout.addLayout(grid)

        # Arm Servo Control
        arm_label = QLabel("Arm Servo Control")
        self.arm_slider = QSlider(Qt.Horizontal)
        self.arm_slider.setRange(0, 180)
        self.arm_slider.setValue(90)
        layout.addWidget(arm_label)
        layout.addWidget(self.arm_slider)

        # UV LED Control
        self.uv_toggle = QCheckBox("UV LED On/Off")
        layout.addWidget(self.uv_toggle)

        # Ultrasonic Servo Control
        ultra_label = QLabel("Ultrasonic Servo Direction")
        h_ultra = QHBoxLayout()
        self.ultra_left = QPushButton("Look Left")
        self.ultra_forward = QPushButton("Look Forward")
        self.ultra_right = QPushButton("Look Right")
        h_ultra.addWidget(self.ultra_left)
        h_ultra.addWidget(self.ultra_forward)
        h_ultra.addWidget(self.ultra_right)

        layout.addWidget(ultra_label)
        layout.addLayout(h_ultra)

        # Disinfection Routine
        disinfect_label = QLabel("Disinfection Routine")
        h_disinfect = QHBoxLayout()
        self.start_disinfect = QPushButton("Start")
        self.stop_disinfect = QPushButton("Stop")
        h_disinfect.addWidget(self.start_disinfect)
        h_disinfect.addWidget(self.stop_disinfect)

        layout.addWidget(disinfect_label)
        layout.addLayout(h_disinfect)

        # Connect Signals
        self.forward.clicked.connect(lambda: self.send_cmd(0.2, 0, 0))
        self.backward.clicked.connect(lambda: self.send_cmd(-0.2, 0, 0))
        self.left.clicked.connect(lambda: self.send_cmd(0, 0.2, 0))
        self.right.clicked.connect(lambda: self.send_cmd(0, -0.2, 0))
        self.rotate_left.clicked.connect(lambda: self.send_cmd(0, 0, 0.5))
        self.rotate_right.clicked.connect(lambda: self.send_cmd(0, 0, -0.5))
        self.arm_slider.valueChanged.connect(self.send_arm)
        self.uv_toggle.stateChanged.connect(self.send_uv)
        self.ultra_left.clicked.connect(lambda: self.send_ultra("L"))
        self.ultra_forward.clicked.connect(lambda: self.send_ultra("F"))
        self.ultra_right.clicked.connect(lambda: self.send_ultra("R"))

        self.setLayout(layout)

    def send_cmd(self, vx, vy, omega):
        twist = Twist()
        twist.linear.x = vx
        twist.linear.y = vy
        twist.angular.z = omega
        self.ros_node.cmd_vel_pub.publish(twist)

    def send_arm(self, value):
        msg = Int32()
        msg.data = value
        self.ros_node.arm_pub.publish(msg)

    def send_uv(self, state):
        msg = Bool()
        msg.data = (state == Qt.Checked)
        self.ros_node.uv_pub.publish(msg)

    def send_ultra(self, direction):
        msg = String()
        msg.data = direction
        self.ros_node.ultra_servo_pub.publish(msg)


class MainWindow(QMainWindow):
    def __init__(self, ros_node):
        super().__init__()
        self.setWindowTitle("UV Disinfection Robot Control")

        self.tabs = QTabWidget()
        self.manual_tab = ManualControlTab(ros_node)
        self.tabs.addTab(QWidget(), "Live Feed & Map")
        self.tabs.addTab(self.manual_tab, "Manual Control")

        self.setCentralWidget(self.tabs)


def main(args=None):
    rclpy.init(args=args)
    ros_node = ROS2Publisher()

    app = QApplication(sys.argv)
    win = MainWindow(ros_node)
    win.show()

    sys.exit(app.exec_())
    ros_node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
