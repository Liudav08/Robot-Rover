import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from scservo_sdk import PortHandler, PacketHandler

# name, servo ID, lowest and highest allowed position
JOINTS = [
    ('shoulder_pan', 1, 843, 3385),
    ('shoulder_lift', 2, 897, 3243),
    ('elbow_flex', 3, 788, 2997),
    ('wrist_flex', 4, 847, 3148),
    ('wrist_roll', 5, 347, 3748),   # stops before the cable twists too far
    ('gripper', 6, 1853, 3272),
]
SPEED = 200      # steps per second, about 18 degrees per second
STRENGTH = 700   # out of 1000
MARGIN = 40      # stay this many steps away from each end


def to_angle(name, low, high, raw):
    if name == 'gripper':
        return -0.17 + (raw - low) / (high - low) * 1.92
    return (raw - (low + high) / 2) * 2 * math.pi / 4095


def to_raw(name, low, high, angle):
    if name == 'gripper':
        raw = low + (angle + 0.17) / 1.92 * (high - low)
    else:
        raw = (low + high) / 2 + angle * 4095 / (2 * math.pi)
    return int(min(high - MARGIN, max(low + MARGIN, raw)))


class SliderArm(Node):

    def __init__(self):
        super().__init__('slider_arm')
        self.port = PortHandler('/dev/ttyACM0')
        self.port.openPort()
        self.port.setBaudRate(1000000)
        self.servo = PacketHandler(0)
        self.angles = {}         # where each joint is now
        self.last_target = {}    # the last slider value for each joint
        self.picked_up = set()   # joints that follow their slider
        self.sent = {}           # the last position sent to each servo

        volts = self.servo.read1ByteTxRx(self.port, 1, 62)[0] / 10
        if volts < 11 or volts > 13:
            raise SystemExit(f'Servo voltage is {volts} V, it should be about 12 V.')
        for name, servo_id, low, high in JOINTS:
            self.write(1, servo_id, 41, 20)
            self.write(2, servo_id, 46, SPEED)
            self.write(2, servo_id, 48, STRENGTH)
        self.hold()

        self.pub = self.create_publisher(JointState, 'joint_states', 10)
        self.timer = self.create_timer(1 / 30, self.send)
        self.sub = self.create_subscription(JointState, 'arm_targets', self.move, 10)
        self.get_logger().info(f'{volts} V. Holding the arm where it is.')

    def write(self, size, servo_id, address, value):
        write = self.servo.write1ByteTxRx if size == 1 else self.servo.write2ByteTxRx
        for attempt in range(3):
            if write(self.port, servo_id, address, value)[0] == 0:
                return True
        return False

    def read_position(self, servo_id):
        for attempt in range(3):
            raw, result, error = self.servo.read2ByteTxRx(self.port, servo_id, 56)
            if result == 0:
                return raw
        return None

    def hold(self):
        """Tell every joint to stay exactly where it is, with its motor on."""
        for name, servo_id, low, high in JOINTS:
            raw = self.read_position(servo_id)
            if raw is None or raw > 4095:
                raise SystemExit(f'{name}: cannot use position {raw}')
            self.write(2, servo_id, 42, raw)
            self.write(1, servo_id, 40, 1)

    def motors_off(self):
        for name, servo_id, low, high in JOINTS:
            if not self.write(1, servo_id, 40, 0):
                print(f'{name} may still be on, unplug the 12V')

    def send(self):
        for name, servo_id, low, high in JOINTS:
            raw = self.read_position(servo_id)
            if raw is None:
                return
            self.angles[name] = to_angle(name, low, high, raw)
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(self.angles.keys())
        msg.position = list(self.angles.values())
        self.pub.publish(msg)

    def move(self, msg):
        targets = dict(zip(msg.name, msg.position))
        for name, servo_id, low, high in JOINTS:
            if name not in targets or name not in self.angles:
                continue
            target = targets[name]
            now = self.angles[name]
            before = self.last_target.get(name, target)
            self.last_target[name] = target
            if name not in self.picked_up:
                close = abs(target - now) < 0.12
                passed = (before - now) * (target - now) < 0
                if not close and not passed:
                    continue
                self.picked_up.add(name)
                self.get_logger().info(f'{name} now follows its slider')
            raw = to_raw(name, low, high, target)
            if raw != self.sent.get(name) and self.write(2, servo_id, 42, raw):
                self.sent[name] = raw


rclpy.init()
node = SliderArm()
try:
    rclpy.spin(node)
except KeyboardInterrupt:
    pass
finally:
    node.port.is_using = False
    try:
        node.hold()
        input('Stopped. Hold the arm, then press Enter to turn the motors off. ')
    finally:
        node.port.is_using = False
        node.motors_off()
