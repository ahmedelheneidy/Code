import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Int32, String
from sensor_msgs.msg import Image
from geometry_msgs.msg import Twist
import serial
import threading
import queue
import time
import cv2
from cv_bridge import CvBridge

class SerialBridgeNode(Node):
    def __init__(self):
        super().__init__('pi_serial_bridge')
        self.ser = serial.Serial('/dev/ttyACM0', 115200, timeout=0.05)
        self.command_queue = queue.Queue()

        # ROS Subscribers
        self.create_subscription(Twist, '/cmd_vel', self.cmd_vel_callback, 5)
        self.create_subscription(Int32, '/arm_servo', self.arm_servo_callback, 5)
        self.create_subscription(Bool, '/uv_led', self.uv_led_callback, 5)
        self.create_subscription(String, '/ultrasonic_servo_cmd', self.ultra_servo_callback, 5)
        self.create_subscription(String, '/ultrasonic_ping', self.ultra_ping_callback, 5)

        # ROS Publishers
        self.ultra_pub = self.create_publisher(Int32, '/ultrasonic_distance', 5)
        self.camera_pub = self.create_publisher(Image, '/camera/image_raw', 5)

        # CvBridge for image conversion
        self.bridge = CvBridge()

        # Threads for IO
        self.running = True
        threading.Thread(target=self.serial_writer_thread, daemon=True).start()
        threading.Thread(target=self.serial_reader_thread, daemon=True).start()
        threading.Thread(target=self.camera_thread, daemon=True).start()

    def enqueue_command(self, cmd: str):
        self.command_queue.put(cmd)

    def cmd_vel_callback(self, msg):
        vx = int(msg.linear.x * 100)
        vy = int(msg.linear.y * 100)
        om = int(msg.angular.z * 100)
        self.enqueue_command(f"V {vx} {vy} {om}\n")

    def arm_servo_callback(self, msg):
        self.enqueue_command(f"S {msg.data}\n")

    def uv_led_callback(self, msg):
        val = 1 if msg.data else 0
        self.enqueue_command(f"R {val}\n")

    def ultra_servo_callback(self, msg):
        if msg.data in ['L', 'F', 'R']:
            self.enqueue_command(f"M {msg.data}\n")

    def ultra_ping_callback(self, msg):
        self.enqueue_command("P\n")

    def serial_writer_thread(self):
        while self.running:
            try:
                cmd = self.command_queue.get(timeout=0.1)
                self.ser.write(cmd.encode())
            except queue.Empty:
                continue

    def serial_reader_thread(self):
        last_logged = time.time()
        while self.running:
            try:
                if self.ser.in_waiting:
                    line = self.ser.readline().decode(errors='ignore').strip()
                    now = time.time()
                    if now - last_logged > 5:
                        self.get_logger().info(f"[SERIAL READ {now:.2f}] Line: {line}")
                        last_logged = now
                    if line.startswith('DIST'):
                        parts = line.split()
                        if len(parts) == 2:
                            try:
                                distance = int(parts[1])
                                msg = Int32()
                                msg.data = distance
                                self.ultra_pub.publish(msg)
                            except ValueError:
                                self.get_logger().warn(f"Malformed distance: {parts[1]}")
                time.sleep(0.005)
            except Exception as e:
                self.get_logger().error(f"Serial read error: {e}")

    def camera_thread(self):
        cap = cv2.VideoCapture(0)
        if not cap.isOpened():
            self.get_logger().error("Camera /dev/video0 not accessible")
            return
        while self.running:
            ret, frame = cap.read()
            if ret:
                try:
                    frame = cv2.resize(frame, (640, 480))
                    msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
                    self.camera_pub.publish(msg)
                    time.sleep(0.07)  # Limit to ~14 FPS
                except Exception as e:
                    self.get_logger().error(f"Image publish failed: {e}")
        cap.release()

    def destroy_node(self):
        self.running = False
        if self.ser.is_open:
            self.ser.close()
        super().destroy_node()

if __name__ == '__main__':
    rclpy.init()
    node = SerialBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()