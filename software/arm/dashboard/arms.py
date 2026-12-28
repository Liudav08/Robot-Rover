"""Talks to the arms: real ones over USB, or simulated ones for practice.

Both kinds have the same methods, so the rest of the program can't tell them apart.
Joint values are degrees from the middle of each joint's calibrated range, the same as
LeRobot. The gripper is 0 (closed) to 100 (open).

Nothing here writes to the servos' permanent memory, so calibration is never changed.
"""

import errno
import glob
import math
import os
import subprocess
import sys
import time
from dataclasses import dataclass

import serial
from scservo_sdk import COMM_SUCCESS, GroupSyncRead, GroupSyncWrite, PacketHandler, PortHandler
from serial.tools import list_ports

if os.name == 'posix':
    import fcntl
    import termios
    # pyserial lets termios.error through when a cable is pulled, and it isn't an OSError
    CABLE_ERRORS = (OSError, termios.error)
else:
    CABLE_ERRORS = (OSError,)          # pyserial's own errors are OSErrors too

JOINTS = ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll', 'gripper']
BODY = JOINTS[:-1]
IDS = {name: i + 1 for i, name in enumerate(JOINTS)}
NAMES = {'shoulder_pan': 'base', 'shoulder_lift': 'shoulder', 'elbow_flex': 'elbow',
         'wrist_flex': 'wrist flex', 'wrist_roll': 'wrist roll', 'gripper': 'gripper'}

# Where the arms go to rest: folded up, a little above the table. It works for any calibrated arm,
# because calibration puts zero in the middle of each joint's range. There is no official SO-101
# rest pose. This is MuJoCo Menagerie's for the SO-100 (0, -100, 93, 68, 0, 0), opened out so the
# model clears itself by about 12 mm and the table by about 30 mm.
REST = {'shoulder_pan': 0, 'shoulder_lift': -95, 'elbow_flex': 85, 'wrist_flex': 60,
        'wrist_roll': 0, 'gripper': 5}

BAUD = 1_000_000
STEPS = 4095
USB_VENDOR = 0x1A86   # the USB chip on the Waveshare servo board

# Servo registers (address)
MIN_LIMIT, MAX_LIMIT = 9, 11
TORQUE_ON, ACCELERATION, GOAL, GOAL_SPEED, STRENGTH = 40, 41, 42, 46, 48
POSITION, VOLTS, TEMPERATURE = 56, 62, 63
STATUS_START, STATUS_LENGTH = TORQUE_ON, TEMPERATURE - TORQUE_ON + 1   # all of these in one read

# The follower's wrist roll stops here so the cable doesn't twist too far (from slider_arm.py)
WRIST_ROLL_LIMITS = (347, 3748)
MARGIN = 20           # steps kept clear of each end of a joint, about 2 degrees
FAILS_TO_SKIP = 3     # failed readings in a row before a servo is left out of the fast reading
RETRY_EVERY = 0.25    # seconds between tries to reach a servo that was left out


def listed(joints):
    return ', '.join(NAMES[name] for name in joints)


class ArmError(Exception):
    """Something is wrong with an arm. The message is shown on the page."""


@dataclass
class Reading:
    """What the servos said. Joints that didn't answer are only in `missing`."""
    angles: dict      # joint -> degrees, or 0 to 100 for the gripper
    temps: dict       # joint -> degrees C
    volts: float      # None if no servo answered
    off: list         # joints whose motor is off
    missing: list     # joints that didn't answer


class Calibration:
    """Turns servo steps into joint values and back, using the limits stored in the servos.

    A servo that has never answered has no limits yet.
    """

    def __init__(self, limits):
        self.limits = limits     # joint -> (lowest step, highest step)

    def problem(self):
        for name, (low, high) in self.limits.items():
            full_turn = low == 0 and high >= STEPS
            if low >= high or (full_turn and name != 'wrist_roll'):
                return f'{NAMES[name]} is not calibrated. Calibrate this arm with LeRobot first.'
        return None

    def to_angle(self, name, step):
        low, high = self.limits[name]
        if name == 'gripper':
            return (step - low) / (high - low) * 100
        return (step - (low + high) / 2) * 360 / STEPS

    def to_step(self, name, angle):
        low, high = self.limits[name]
        if name == 'gripper':
            return round(low + angle / 100 * (high - low))
        return round((low + high) / 2 + angle * STEPS / 360)

    def safe_range(self, name):
        """The lowest and highest joint value the program will ask for."""
        low, high = self.limits[name]
        if name == 'gripper':
            return 0.0, 100.0
        if name == 'wrist_roll':
            low, high = max(low, WRIST_ROLL_LIMITS[0]), min(high, WRIST_ROLL_LIMITS[1])
        return self.to_angle(name, low + MARGIN), self.to_angle(name, high - MARGIN)

    def clamp(self, name, angle):
        low, high = self.safe_range(name)
        return min(high, max(low, angle))

    def past_end(self, name, angle):
        """How far a joint value is outside the calibrated range. 0 if it's inside."""
        low, high = (self.to_angle(name, step) for step in self.limits[name])
        return max(low - angle, angle - high, 0)

    def fingerprint(self):
        """The calibrated limits, which are different for every arm. None if not known fully."""
        if self.problem() or len(self.limits) < len(JOINTS):
            return None
        return [list(self.limits[name]) for name in JOINTS]

    def matches(self, fingerprint):
        """Is this the arm with that fingerprint? Goes by the servos that answered."""
        if not fingerprint or self.problem() or len(self.limits) < 4:
            return False
        return all(list(self.limits[name]) == saved
                   for name, saved in zip(JOINTS, fingerprint) if name in self.limits)


def signed(value, sign_bit=15):
    """Feetech servos store negative numbers as a sign bit plus a size."""
    size = value & ((1 << sign_bit) - 1)
    return -size if value & (1 << sign_bit) else size


class ServoArm:
    """A real SO-101 arm on a USB port."""

    simulated = False

    def __init__(self, port):
        self.port = port
        self.calibration = None
        self._missing = []           # joints left out of the fast reading, next to retry first
        self._fails = dict.fromkeys(JOINTS, 0)
        self._last_retry = 0.0
        self._reader = None
        if other_users(port):
            raise ArmError(in_use(port))      # don't disturb it, not even to look
        self._servo = PacketHandler(0)
        self._handler = PortHandler(port)
        self._handler.baudrate = BAUD
        try:
            self._handler.openPort()
            self._lock()
        except CABLE_ERRORS as error:
            self.close()
            raise ArmError(self._why_not_open(error)) from error

    def _lock(self):
        """Keep other programs out while we use the port. Windows does this by itself."""
        if os.name == 'posix':
            fcntl.flock(self._handler.ser.fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            fcntl.ioctl(self._handler.ser.fd, termios.TIOCEXCL)

    def _why_not_open(self, error):
        code = getattr(error, 'errno', None)
        if code in (errno.EBUSY, errno.EAGAIN) or (os.name == 'nt' and 'denied' in str(error)):
            return in_use(self.port)
        if code == errno.EACCES:
            return (f'No permission to use {self.port}. On Linux, run "sudo usermod -aG dialout '
                    '$USER", then log out and back in.')
        return f'Could not open {self.port}. Is it plugged in?'

    # Reading. None of this moves a motor or changes a servo.

    def check(self):
        """Read the calibration of every servo that answers. Fails only if none do."""
        self.calibration = Calibration({})
        self._missing = [name for name in JOINTS if not self._read_limits(name)]
        if len(self._missing) == len(JOINTS):
            raise ArmError(f'No servos answered on {self.port}. Is the arm\'s power supply on?')

    def _read_limits(self, name):
        low = self._get(IDS[name], MIN_LIMIT, 2)
        high = None if low is None else self._get(IDS[name], MAX_LIMIT, 2)
        if high is None:
            return False
        self.calibration.limits[name] = (low, high)
        return True

    def read_volts(self):
        for servo_id in IDS.values():
            value = self._get(servo_id, VOLTS, 1)
            if value is not None:
                return value / 10
        return None

    def read(self):
        """One reading from every servo that answers."""
        asked = [name for name in JOINTS if name not in self._missing]
        found = self._read_together(asked)
        if found is None:
            # One bad servo spoils the group, so ask each by itself to find out which
            found = {}
            for name in asked:
                data = self._read_one(name)
                if data:
                    found[name] = data
                else:
                    self._fails[name] += 1
                    if self._fails[name] >= FAILS_TO_SKIP:
                        self._missing.append(name)
        for name in found:
            self._fails[name] = 0
        self._retry_missing(found)
        return self._decode(found)

    def _read_together(self, names):
        """All of `names` in one quick exchange, or None if any didn't answer."""
        if not names:
            return {}
        if not self._reader or list(self._reader.data_dict) != [IDS[name] for name in names]:
            self._reader = GroupSyncRead(self._handler, self._servo, STATUS_START, STATUS_LENGTH)
            for name in names:
                self._reader.addParam(IDS[name])
        with self._cable():
            self._drop_old()
            if self._reader.txRxPacket() == COMM_SUCCESS:
                found = {name: self._reader.data_dict[IDS[name]] for name in names}
                if all(len(data) == STATUS_LENGTH for data in found.values()):
                    return found
            self._clear()
        return None

    def _read_one(self, name):
        with self._cable():
            self._drop_old()
            data, result, _error = self._servo.readTxRx(
                self._handler, IDS[name], STATUS_START, STATUS_LENGTH)
            if result == COMM_SUCCESS and len(data) == STATUS_LENGTH:
                return data
            self._clear()
        return None

    def _retry_missing(self, found):
        """Now and then, try a servo that went quiet. Waiting for one slows the others down."""
        if not self._missing or time.monotonic() - self._last_retry < RETRY_EVERY:
            return
        self._last_retry = time.monotonic()
        while self._missing:
            name = self._missing.pop(0)
            data = self._read_one(name)
            if not data or not (name in self.calibration.limits or self._read_limits(name)):
                self._missing.append(name)
                return
            found[name] = data
            self._fails[name] = 0

    def _decode(self, found):
        angles, temps, volts, off = {}, {}, [], []
        for name in JOINTS:
            if name not in found:
                continue
            data, at = found[name], POSITION - STATUS_START
            angles[name] = self.calibration.to_angle(name, signed(data[at] | data[at + 1] << 8))
            volts.append(data[VOLTS - STATUS_START] / 10)
            temps[name] = data[TEMPERATURE - STATUS_START]
            if data[TORQUE_ON - STATUS_START] == 0:
                off.append(name)
        return Reading(angles, temps, min(volts, default=None), off,
                       [name for name in JOINTS if name not in found])

    # Writing

    def hold(self, angles, strength):
        """Turn the motors on, holding the given pose. strength: joint -> 0 to 1000."""
        for name, servo_id in IDS.items():
            self._set(name, ACCELERATION, 1, 254)
            self._set(name, GOAL_SPEED, 2, 0)      # 0 means no limit: control.py sets the pace
            self._set(name, STRENGTH, 2, strength[name])
            # The goal goes first, or the servo would jump to its old one
            goal = self._goal_step(name, angles[name])
            self._set(name, GOAL, 2, goal)
            if self._get(servo_id, GOAL, 2) != goal:
                raise ArmError(f'The {NAMES[name]} servo did not accept its position. '
                               'Its motor is still off.')
            self._set(name, TORQUE_ON, 1, 1)

    def move(self, angles):
        """Send every joint a new position. Only has an effect while the motors are on."""
        writer = GroupSyncWrite(self._handler, self._servo, GOAL, 2)
        for name, angle in angles.items():
            step = self._goal_step(name, angle)
            writer.addParam(IDS[name], [step & 0xFF, step >> 8])
        with self._cable():
            writer.txPacket()

    def motors_off(self):
        """Turn every motor off. Returns the joints that didn't answer and may still be on."""
        unsure = []
        for name in JOINTS:
            try:
                self._set(name, TORQUE_ON, 1, 0)
            except CableError:
                raise
            except ArmError:
                unsure.append(name)
        return unsure

    def close(self):
        ser = self._handler.ser
        try:
            if ser and os.name == 'posix':
                fcntl.ioctl(ser.fd, termios.TIOCNXCL)
        except (TypeError, *CABLE_ERRORS):
            pass                        # already gone
        try:
            if ser:
                self._handler.closePort()
        except CABLE_ERRORS:
            pass

    # Helpers

    def _goal_step(self, name, angle):
        low, high = self.calibration.limits[name]
        return min(high, max(low, self.calibration.to_step(name, angle)))

    def _get(self, servo_id, address, size):
        for _ in range(3):
            with self._cable():
                self._drop_old()
                data, result, _error = self._servo.readTxRx(self._handler, servo_id, address, size)
                if result == COMM_SUCCESS and len(data) == size:
                    return int.from_bytes(bytes(data), 'little')
                self._clear()
        return None

    def _set(self, name, address, size, value):
        write = self._servo.write1ByteTxRx if size == 1 else self._servo.write2ByteTxRx
        for _ in range(3):
            with self._cable():
                self._drop_old()
                result, _error = write(self._handler, IDS[name], address, value)
                if result == COMM_SUCCESS:
                    return
                self._clear()
        raise ArmError(f'The {NAMES[name]} servo is not answering. Check its cable.')

    def _drop_old(self):
        """Forget answers that came late. An answer doesn't say which question it was for."""
        self._handler.ser.reset_input_buffer()

    def _clear(self):
        """After a failed exchange, give a late answer a moment to arrive so it can be dropped."""
        self._handler.is_using = False
        time.sleep(0.005)
        self._drop_old()

    def _cable(self):
        return _Cable(self)


class _Cable:
    """Turns 'the USB cable came out' errors into one clear message."""

    def __init__(self, arm):
        self.arm = arm

    def __enter__(self):
        return self

    def __exit__(self, kind, error, _trace):
        if kind and issubclass(kind, CABLE_ERRORS):
            self.arm._handler.is_using = False
            raise CableError(
                f'Lost the connection to {self.arm.port}. Check the USB cable.') from error


class CableError(ArmError):
    """The USB connection is gone, so the arm can't be read or told anything."""


class SimArm:
    """A pretend arm for practice mode and tests."""

    simulated = True
    LIMITS = {
        'follower': [(843, 3385), (897, 3243), (788, 2997), (847, 3148), (0, 4095), (1853, 3272)],
        'leader': [(760, 3350), (850, 3200), (900, 3120), (830, 3140), (0, 4095), (2010, 3180)],
    }
    # How the pretend person moves the leader: (middle, size, seconds per swing)
    WAVE = [(0, 45, 11), (-35, 35, 9), (30, 38, 7), (25, 30, 6), (0, 60, 13), (45, 45, 5)]

    def __init__(self, role, moves=None):
        self.role = role
        self.port = f'practice {role}'
        self.moves = role == 'leader' if moves is None else moves
        self.calibration = Calibration(dict(zip(JOINTS, self.LIMITS[role])))
        self.angles = {name: float(angle) for name, angle in REST.items()}
        self.goal = dict(self.angles)
        self.on = False
        self.volts = 12.1 if role == 'follower' else 5.0
        self.blocked = set()       # joints that can't move, for tests
        self.dead = set()          # joints that don't answer, for tests
        self.unplugged = False
        self._last = time.monotonic()
        self._waved = 0.0

    def check(self):
        pass

    def read_volts(self):
        return self.volts

    def read(self):
        if self.unplugged:
            raise CableError(f'Lost the connection to {self.port}. Check the USB cable.')
        self._step()
        there = [name for name in JOINTS if name not in self.dead]
        return Reading({name: self.angles[name] for name in there},
                       {name: 30 + JOINTS.index(name) for name in there},
                       self.volts if there else None,
                       [] if self.on else there,
                       [name for name in JOINTS if name in self.dead])

    def hold(self, angles, strength):
        self.goal = dict(angles)
        self.on = True

    def move(self, angles):
        if self.unplugged:
            raise CableError(f'Lost the connection to {self.port}. Check the USB cable.')
        self.goal.update(angles)

    def motors_off(self):
        self.on = False
        self._waved = 0.0
        return [name for name in JOINTS if name in self.dead]

    def close(self):
        pass

    def _step(self):
        now = time.monotonic()
        dt, self._last = min(0.1, now - self._last), now
        if self.on:
            for name in JOINTS:
                if name not in self.blocked:
                    gap = self.goal[name] - self.angles[name]
                    change = gap * (1 - math.exp(-dt / 0.06))
                    self.angles[name] += max(-270 * dt, min(270 * dt, change))
        elif self.moves:
            self._waved += dt
            for name, (middle, size, period) in zip(JOINTS, self.WAVE):
                target = middle + size * math.sin(2 * math.pi * self._waved / period)
                self.angles[name] += (target - self.angles[name]) * min(1, dt * 1.5)


def in_use(port):
    return f'{port} is in use by another program, such as LeRobot. Close it and try again.'


def other_users(port):
    """Process IDs of other programs that have the port open. Empty if there's no way to tell.

    Many programs, LeRobot included, don't lock the port, so opening it would work and then
    both programs would talk over each other.
    """
    found = set()
    try:
        if sys.platform == 'darwin':
            # The same device has two names on a Mac
            names = {port, port.replace('/dev/cu.', '/dev/tty.')}
            done = subprocess.run(['lsof', '-t', '-w', *names], capture_output=True, text=True,
                                  timeout=3)
            found = {int(pid) for pid in done.stdout.split()}
        elif sys.platform.startswith('linux'):
            device = os.path.realpath(port)
            for link in glob.glob('/proc/[0-9]*/fd/*'):
                try:
                    if os.readlink(link) == device:
                        found.add(int(link.split('/')[2]))
                except OSError:
                    pass                # that program just closed, or belongs to someone else
    except (OSError, subprocess.SubprocessError):
        pass
    return found - {os.getpid()}


def usb_ports():
    """USB serial ports, with the servo boards first."""
    ports = [p for p in list_ports.comports() if p.vid is not None]
    ports.sort(key=lambda p: (p.vid != USB_VENDOR, p.device))
    return [{'port': p.device, 'name': p.description or p.device,
             'servo_board': p.vid == USB_VENDOR} for p in ports]
