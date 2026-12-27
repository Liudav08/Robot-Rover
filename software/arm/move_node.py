import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64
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

ROLL_ID = 5
ROLL_MIDDLE = 2047.5
ROLL_LIMIT = 520   # steps either side of the middle, about 45 degrees


class ArmNode(Node):

    def __init__(self):
        super().__init__('arm_node')
        self.port = PortHandler('/dev/ttyACM0')
        self.port.openPort()
        self.port.setBaudRate(1000000)
        self.servo = PacketHandler(0)
        for name, servo_id, low, high in JOINTS:
            self.servo.write1ByteTxRx(self.port, servo_id, 40, 0)
        self.pub = self.create_publisher(JointState, 'joint_states', 10)
        self.timer = self.create_timer(1 / 30, self.send)
        self.sub = self.create_subscription(Float64, 'wrist_roll_target', self.move, 10)

    def move(self, msg):
        angle = msg.data
        raw = angle*4095/(2*math.pi) + ROLL_MIDDLE # your formula goes here
        raw = min(ROLL_MIDDLE + ROLL_LIMIT, max(ROLL_MIDDLE - ROLL_LIMIT, raw))
        raw = int(raw)
        self.get_logger().info(f'angle {angle:.2f} -> raw {raw}')
        self.servo.write1ByteTxRx(self.port, ROLL_ID, 41, 20)    # gentle start and stop
        self.servo.write2ByteTxRx(self.port, ROLL_ID, 46, 300)   # speed, about 26 deg/s
        self.servo.write2ByteTxRx(self.port, ROLL_ID, 48, 500)   # half strength
        self.servo.write2ByteTxRx(self.port, ROLL_ID, 42, raw)   # where to go
        self.servo.write1ByteTxRx(self.port, ROLL_ID, 40, 1)     # motor on

    def motors_off(self):
        self.port.is_using = False
        for name, servo_id, low, high in JOINTS:
            for attempt in range(3):
                result, error = self.servo.write1ByteTxRx(self.port, servo_id, 40, 0)
                if result == 0:
                    break
            else:
                print(f'{name} may still be on, unplug the 12V')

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
node = ArmNode()
try:
    rclpy.spin(node)
except KeyboardInterrupt:
    pass
finally:
    node.motors_off()