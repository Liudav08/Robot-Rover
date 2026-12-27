import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from scservo_sdk import PortHandler, PacketHandler

# name, servo ID, range_min, range_max
JOINTS = [
    ('shoulder_pan', 1, 843, 3385),
    ('shoulder_lift', 2, 897, 3243),
    ('elbow_flex', 3, 788, 2997),
    ('wrist_flex', 4, 847, 3148),
    ('wrist_roll', 5, 0, 4095),
    ('gripper', 6, 1853, 3272),
]


class ArmReader(Node):

    def __init__(self):
        super().__init__('arm_reader')
        self.port = PortHandler('/dev/ttyACM0')
        self.port.openPort()
        self.port.setBaudRate(1000000)
        self.servo = PacketHandler(0)
        for name, servo_id, low, high in JOINTS:
            self.servo.write1ByteTxRx(self.port, servo_id, 40, 0)
        self.pub = self.create_publisher(JointState, 'joint_states', 10)
        self.timer = self.create_timer(1 / 30, self.send)


    def send(self):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        for name, servo_id, low, high in JOINTS:
            raw, result, error = self.servo.read2ByteTxRx(self.port, servo_id, 56)
            if result != 0:
                return
            if name == 'gripper':
                opened = (raw - low) / (high - low)
                angle = -0.17 + opened * 1.92
            else:
                angle = (raw - (low + high) / 2) * 2 * math.pi / 4095
            msg.name.append(name)
            msg.position.append(angle)
        self.pub.publish(msg)


rclpy.init()
rclpy.spin(ArmReader())