"""Checks the dashboard without any hardware.

    .venv/bin/python -m unittest discover tests        (Windows: .venv\\Scripts\\python)

Add -k Practice, -k Servos, -k Server, -k Setup or -k Angles to run one group.

FakeServos answers real Feetech packets through a pretend serial port, so the code that
talks to the servos is tested too, not only the simulated arms.
"""

import asyncio
import base64
import io
import json
import os
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path
from unittest import mock

sys.path.insert(0, str(Path(__file__).parents[1]))

import arms                                                         # noqa: E402
import control                                                      # noqa: E402
import server                                                       # noqa: E402
import start                                                        # noqa: E402
from arms import BODY, JOINTS, ArmError, CableError, Calibration, ServoArm, SimArm   # noqa: E402

FOLLOWER = SimArm.LIMITS['follower']
LEADER = SimArm.LIMITS['leader']


class FakeServos:
    """Six servos on a pretend serial port. Motors that are on go straight to their goal."""

    def __init__(self, limits, volts):
        import pty
        import tty
        self.end, other = pty.openpty()
        tty.setraw(self.end)
        tty.setraw(other)
        self.port = os.ttyname(other)
        self.silent = set()
        self.writes = []             # (servo, address, bytes) in the order they arrived
        self.memory = {}
        for servo, (low, high) in enumerate(limits, 1):
            self.memory[servo] = bytearray(128)
            self.put(servo, 9, low)
            self.put(servo, 11, high)
            self.put(servo, 56, (low + high) // 2)
            self.memory[servo][62] = round(volts * 10)
            self.memory[servo][63] = 31
        threading.Thread(target=self.run, daemon=True).start()

    def put(self, servo, address, value):
        self.memory[servo][address:address + 2] = value.to_bytes(2, 'little')

    def word(self, servo, address):
        return int.from_bytes(self.memory[servo][address:address + 2], 'little')

    def write(self, servo, address, data):
        if servo in self.silent:
            return
        self.writes.append((servo, address, bytes(data)))
        self.memory[servo][address:address + len(data)] = data
        if self.memory[servo][40]:
            self.put(servo, 56, self.word(servo, 42))

    def answer(self, servo, data=b''):
        if servo not in self.silent:
            body = bytes([servo, len(data) + 2, 0]) + bytes(data)
            os.write(self.end, b'\xff\xff' + body + bytes([~sum(body) & 0xFF]))

    def run(self):
        buffer = b''
        while True:
            buffer += os.read(self.end, 1024)
            while len(buffer) >= 6 and len(buffer) >= buffer[3] + 4:
                packet, buffer = buffer[:buffer[3] + 4], buffer[buffer[3] + 4:]
                assert packet[:2] == b'\xff\xff' and packet[-1] == ~sum(packet[2:-1]) & 0xFF
                servo, kind, body = packet[2], packet[4], packet[5:-1]
                if kind == 2:                                         # read
                    self.answer(servo, self.memory[servo][body[0]:body[0] + body[1]])
                elif kind == 3:                                       # write
                    self.write(servo, body[0], body[1:])
                    self.answer(servo)
                elif kind == 0x82:                                    # read several
                    for each in body[2:]:
                        self.answer(each, self.memory[each][body[0]:body[0] + body[1]])
                elif kind == 0x83:                                    # write several
                    size = body[1] + 1
                    for i in range(2, len(body), size):
                        self.write(body[i], body[0], body[i + 1:i + size])


class Base(unittest.TestCase):

    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.settings = control.Settings(Path(folder.name) / 'settings.json')
        self.control = control.Controller(self.settings)
        self.control.start()
        self.addCleanup(self.control.shut_down)

    def do(self, command, **options):
        return self.control.call(command, **options).result(timeout=10)

    def refuses(self, text, command, **options):
        with self.assertRaises(ArmError) as caught:
            self.do(command, **options)
        self.assertIn(text, str(caught.exception))

    def wait(self, state, timeout=15):
        end = time.monotonic() + timeout
        while self.control.state != state:
            self.assertLess(time.monotonic(), end,
                            f'stuck in {self.control.state}: {self.control.message}')
            time.sleep(0.01)

    def text(self):
        """The newest message, once it has reached the page's snapshot."""
        end = time.monotonic() + 1
        while self.control.snapshot['message'] != self.control.message:
            self.assertLess(time.monotonic(), end, 'the message never reached the page')
            time.sleep(0.01)
        return self.control.snapshot['message']['text']


class Practice(Base):
    """The control rules, on simulated arms."""

    def setUp(self):
        super().setUp()
        self.do('connect', practice=True)
        self.leader = self.control.sides['leader'].arm
        self.follower = self.control.sides['follower'].arm

    def hold_leader_still(self, **angles):
        self.leader.moves = False
        self.leader.angles.update(angles)
        time.sleep(0.1)

    def test_connecting_leaves_motors_off(self):
        self.assertEqual(self.control.state, 'limp')
        self.assertFalse(self.leader.on or self.follower.on)

    def test_follower_eases_to_the_leader_then_follows(self):
        self.hold_leader_still(elbow_flex=20)                # 72 degrees away
        before = self.follower.angles['elbow_flex']
        self.do('follow')
        time.sleep(0.5)
        moved = abs(self.follower.angles['elbow_flex'] - before)
        self.assertGreater(moved, 3)
        self.assertLess(moved, 30, 'jumped instead of easing')
        self.wait('following')
        time.sleep(0.5)
        for name in JOINTS:
            self.assertAlmostEqual(self.follower.angles[name], self.leader.angles[name], delta=2)

    def test_follows_a_moving_leader(self):
        self.do('set_speed', speed='fast')
        self.do('follow')
        self.wait('following')
        time.sleep(2)
        for name in BODY:
            self.assertAlmostEqual(self.follower.angles[name], self.leader.angles[name], delta=8)

    def test_speed_limit(self):
        self.hold_leader_still(**self.follower.angles)
        self.do('follow')
        self.wait('following')
        self.leader.angles['shoulder_pan'] = 80
        time.sleep(1)
        self.assertLess(self.follower.angles['shoulder_pan'], 40)     # slow is 30 a second

    def test_stop_freezes_and_holds(self):
        self.do('follow')
        time.sleep(0.5)
        self.do('stop')
        self.assertEqual(self.control.state, 'holding')
        self.assertTrue(self.follower.on)
        time.sleep(0.3)
        before = dict(self.follower.angles)
        time.sleep(0.5)
        for name in JOINTS:
            self.assertAlmostEqual(self.follower.angles[name], before[name], delta=0.5)

    def test_both_arms_return_to_the_saved_rest(self):
        self.hold_leader_still()
        self.follower.angles.update(shoulder_lift=-60, elbow_flex=50)
        time.sleep(0.1)
        self.do('save_rest')
        self.follower.angles.update(shoulder_lift=0, elbow_flex=0)
        self.leader.angles.update(shoulder_lift=-20, shoulder_pan=30)
        time.sleep(0.1)
        self.do('go_to_rest')
        self.wait('holding')
        self.assertIn('At the rest position', self.text())
        for arm in (self.leader, self.follower):
            self.assertAlmostEqual(arm.angles['shoulder_lift'], -60, delta=1)
            self.assertAlmostEqual(arm.angles['elbow_flex'], 50, delta=1)
            self.assertAlmostEqual(arm.angles['shoulder_pan'], 0, delta=1)

    def test_rest_is_the_standard_pose_unless_one_is_saved(self):
        self.follower.angles['elbow_flex'] = 40
        time.sleep(0.1)
        self.assertEqual(self.control.snapshot['rest'], arms.REST)
        self.do('save_rest')
        time.sleep(0.1)
        self.assertEqual(self.control.snapshot['rest']['elbow_flex'], 40)
        self.do('reset_rest')
        self.do('go_to_rest')
        self.wait('holding')
        for name in JOINTS:
            self.assertAlmostEqual(self.follower.angles[name], arms.REST[name], delta=1)

    def test_following_switches_the_leader_motors_off(self):
        self.do('go_to_rest')
        self.wait('holding')
        self.assertTrue(self.leader.on)
        self.do('follow')
        self.assertFalse(self.leader.on)

    def test_blocked_joint_freezes(self):
        self.follower.blocked.add('elbow_flex')
        self.hold_leader_still(elbow_flex=0)
        self.do('follow')
        self.wait('holding')
        self.assertIn('elbow on the follower is blocked', self.text())

    def test_blocked_gripper_keeps_gripping(self):
        self.follower.blocked.add('gripper')
        self.hold_leader_still(**{**self.follower.angles, 'gripper': 60})
        self.do('follow')
        time.sleep(3)
        self.assertEqual(self.control.state, 'following')
        self.do('stop')
        self.assertGreater(self.follower.goal['gripper'], 40)

    def test_silent_leader_freezes_and_can_come_back(self):
        self.do('follow')
        self.leader.dead.update(JOINTS)
        self.wait('holding', 1)
        self.assertTrue(self.follower.on)
        self.refuses('not answering', 'follow')
        time.sleep(1.2)
        self.leader.dead.clear()
        time.sleep(0.1)
        self.do('follow')                       # without letting the follower drop
        self.assertTrue(self.follower.on)

    def test_joint_pushing_close_to_its_goal_freezes(self):
        self.hold_leader_still(**self.follower.angles)
        self.do('follow')
        self.wait('following')
        self.follower.blocked.add('elbow_flex')
        self.leader.angles['elbow_flex'] -= 9    # under the quick 12 degree rule
        self.wait('holding', control.PUSHING_TIME + 2)
        self.assertIn('elbow on the follower is blocked', self.text())

    def test_a_joint_past_its_end_does_not_jump(self):
        self.follower.angles['elbow_flex'] = 105     # its calibrated end is 97
        time.sleep(0.1)
        for command in ('follow', 'go_to_rest'):
            self.refuses('past the end', command)
        self.assertFalse(self.follower.on or self.leader.on)

    def test_the_loop_survives_any_error_and_the_page_hears_about_it(self):
        self.do('follow')
        with mock.patch.object(self.follower, 'read', side_effect=RuntimeError('surprise')), \
                mock.patch.object(self.follower, 'move', side_effect=RuntimeError('surprise')), \
                self.assertLogs('dashboard'):
            time.sleep(0.2)
            self.assertIn('surprise', self.text())
            self.assertEqual(self.control.snapshot['state'], 'holding')
        self.assertTrue(self.control._thread.is_alive())
        self.do('motors_off')

    def test_does_not_carry_on_moving_after_a_long_pause(self):
        read = self.follower.read
        self.do('follow')
        with mock.patch.object(self.follower, 'read', lambda: time.sleep(1.2) or read()):
            time.sleep(0.1)
        time.sleep(1.4)
        self.assertEqual(self.control.state, 'holding')
        self.assertIn('paused', self.text())

    def test_a_hung_loop_is_reported(self):
        read = self.follower.read
        self.do('follow')
        time.sleep(0.1)
        self.assertFalse(self.control.stalled())
        with mock.patch.object(control, 'STALLED_AFTER', 0.3), \
                mock.patch.object(self.follower, 'read', lambda: time.sleep(0.9) or read()):
            time.sleep(0.6)
            self.assertTrue(self.control.stalled())

    def test_unplugged_follower(self):
        self.do('follow')
        time.sleep(0.2)
        self.follower.unplugged = True
        self.wait('limp', 1)
        self.assertNotIn('follower', self.control.sides)
        self.assertIn('Lost the follower. Check its USB cable', self.text())

    def test_power_loss_does_not_restart_by_itself(self):
        self.do('follow')
        time.sleep(0.2)
        self.follower.on = False
        self.wait('limp', 1)
        time.sleep(0.3)
        self.assertFalse(self.follower.on)
        self.assertIn('lost power', self.text())

    def test_wrist_does_not_spin_round_when_the_leader_passes_180(self):
        self.hold_leader_still(**{**self.follower.angles, 'wrist_roll': 140})
        self.do('set_speed', speed='fast')
        self.do('follow')
        self.wait('following')
        for angle in (160, 175, -178, -165):
            self.leader.angles['wrist_roll'] = angle
            time.sleep(0.2)
        self.assertGreater(self.follower.angles['wrist_roll'], 130)

    def test_stays_inside_the_follower_limits(self):
        self.hold_leader_still(shoulder_lift=-130)
        self.do('follow')
        self.wait('following')
        time.sleep(0.5)
        low, _ = self.follower.calibration.safe_range('shoulder_lift')
        self.assertGreaterEqual(self.follower.goal['shoulder_lift'], low - 0.01)

    def test_a_refused_command_does_not_interrupt(self):
        self.do('follow')
        self.refuses('Already moving', 'follow')
        self.refuses('Press Stop', 'save_rest')
        self.wait('following')

    def test_page_closing_freezes(self):
        self.do('follow')
        self.do('page_closed')
        self.assertEqual(self.control.state, 'holding')

    def test_cannot_disconnect_with_motors_on(self):
        self.do('follow')
        self.refuses('Turn the motors off', 'disconnect')
        self.do('motors_off')
        self.do('disconnect')
        self.assertEqual(self.control.state, 'off')


@unittest.skipIf(os.name == 'nt', 'pretend serial ports need macOS or Linux')
class Servos(Base):
    """The real servo code, against FakeServos."""

    def setUp(self):
        super().setUp()
        # Pretend serial ports on macOS refuse the servos' real speed
        real, arms.BAUD = arms.BAUD, 115200
        self.addCleanup(setattr, arms, 'BAUD', real)

    def connect(self, **arms):
        """Connect and confirm which arm is which, as the user would the first time."""
        ports = {role: fake.port for role, fake in arms.items()}
        return self.do('connect', confirmed=True, **ports)

    def test_connecting_writes_nothing(self):
        leader, follower = FakeServos(LEADER, 5.0), FakeServos(FOLLOWER, 12.1)
        self.connect(leader=leader, follower=follower)
        time.sleep(0.3)
        self.assertEqual(leader.writes + follower.writes, [])
        arms = self.control.snapshot['arms']
        self.assertEqual((arms['leader']['volts'], arms['follower']['volts']), (5.0, 12.1))
        self.assertAlmostEqual(arms['follower']['angles']['elbow_flex'], 0, delta=0.1)
        self.assertGreater(self.control.rate, 20)

    def test_goal_is_set_before_each_motor_turns_on(self):
        follower = FakeServos(FOLLOWER, 12.1)
        start = {servo: follower.word(servo, 56) for servo in range(1, 7)}
        self.connect(follower=follower)
        self.do('go_to_rest')
        self.wait('holding')
        for servo in range(1, 7):
            mine = [(a, d) for s, a, d in follower.writes if s == servo]
            first_on = mine.index((40, b'\x01'))
            goal = [d for a, d in mine[:first_on] if a == 42][-1]
            self.assertAlmostEqual(int.from_bytes(goal, 'little'), start[servo], delta=1)
        self.assertTrue(all(a >= 40 for _, a, _ in follower.writes), 'wrote permanent memory')

    def test_follows_through_real_packets(self):
        leader, follower = FakeServos(LEADER, 5.0), FakeServos(FOLLOWER, 12.1)
        self.connect(leader=leader, follower=follower)
        leader.put(3, 56, (900 + 3120) // 2 + 200)
        self.do('follow')
        self.wait('following')
        time.sleep(0.3)
        self.assertAlmostEqual(follower.word(3, 56), (788 + 2997) // 2 + 200, delta=3)
        self.do('motors_off')
        self.assertEqual([follower.memory[s][40] for s in range(1, 7)], [0] * 6)
        self.assertEqual([w for w in leader.writes if w[1] != 40], [], 'moved the leader')

    def test_leader_on_12_volts_is_refused(self):
        leader = FakeServos(LEADER, 12.0)
        self.refuses('Unplug the leader', 'connect', leader=leader.port)
        self.assertEqual(leader.writes, [])

    def test_a_known_leader_is_recognised_in_the_follower_slot(self):
        self.connect(leader=FakeServos(LEADER, 5.0))
        self.do('disconnect')
        self.refuses('Unplug the leader', 'connect', follower=FakeServos(LEADER, 12.0).port)

    def test_swapped_ports(self):
        self.refuses('swap the two ports', 'connect', follower=FakeServos(LEADER, 5.0).port)

    def test_one_dead_servo_does_not_hide_the_rest(self):
        follower = FakeServos(FOLLOWER, 12.0)
        follower.silent.add(5)
        self.connect(follower=follower)
        self.assertIn('wrist roll on the follower is not answering', self.text())
        time.sleep(0.5)
        arm = self.control.snapshot['arms']['follower']
        self.assertEqual(arm['silent'], ['wrist_roll'])
        self.assertEqual(sorted(arm['temps']), sorted(set(JOINTS) - {'wrist_roll'}))
        self.assertGreater(self.control.rate, 15, 'the dead servo slows down the others')
        self.refuses('wrist roll is not answering', 'go_to_rest')
        follower.silent.clear()                        # plugged back in
        time.sleep(0.6)
        self.assertEqual(self.control.snapshot['arms']['follower']['silent'], [])
        self.do('go_to_rest')

    def test_motors_can_be_turned_off_with_a_dead_servo(self):
        leader, follower = FakeServos(LEADER, 5.0), FakeServos(FOLLOWER, 12.1)
        self.connect(leader=leader, follower=follower)
        self.do('follow')
        self.wait('following')
        follower.silent.add(5)
        self.wait('holding', 2)
        self.assertIn("follower's wrist roll stopped answering", self.text())
        self.do('motors_off')
        self.assertEqual([follower.memory[s][40] for s in range(1, 7)], [0, 0, 0, 0, 1, 0])
        self.assertIn('wrist roll on the follower did not answer', self.text())
        follower.silent.clear()                        # it comes back with its motor still on
        time.sleep(0.6)
        self.assertEqual(self.control.state, 'holding')

    def test_a_lost_arm_reconnects_while_the_other_holds(self):
        leader, follower = FakeServos(LEADER, 5.0), FakeServos(FOLLOWER, 12.1)
        self.connect(leader=leader, follower=follower)
        self.do('follow')
        self.wait('following')
        self.control.sides['leader'].arm._handler.ser.close()
        self.wait('holding', 2)
        self.assertNotIn('leader', self.control.sides)
        self.do('connect', leader=leader.port)         # known already, so no confirming
        self.assertEqual([follower.memory[s][40] for s in range(1, 7)], [1] * 6)
        self.do('follow')
        self.wait('following')

    def test_no_power(self):
        follower = FakeServos(FOLLOWER, 12.0)
        follower.silent.update(range(1, 7))
        self.refuses('power supply', 'connect', follower=follower.port)

    def test_uncalibrated_arm_will_not_move(self):
        follower = FakeServos([(0, 4095)] * 6, 12.0)
        self.connect(follower=follower)
        self.refuses('not calibrated', 'go_to_rest')
        self.assertEqual(follower.writes, [])

    def test_a_new_arm_is_not_connected_until_confirmed(self):
        leader = FakeServos(LEADER, 12.0)              # wrongly on 12 V, and never seen before
        asked = self.do('connect', follower=leader.port)
        self.assertEqual(asked['confirm'],
                         [{'role': 'follower', 'port': leader.port, 'volts': 12}])
        self.assertEqual((self.control.state, self.settings.get('arms')), ('off', None))
        self.assertEqual(leader.writes, [])

    def scan(self, *fakes):
        ports = [{'port': fake.port, 'name': '', 'servo_board': True} for fake in fakes]
        with mock.patch.object(control, 'usb_ports', return_value=ports):
            return self.do('scan')

    def test_scan_warns_about_two_arms_on_12_volts(self):
        leader, follower = FakeServos(LEADER, 12.0), FakeServos(FOLLOWER, 12.0)
        self.assertTrue(all('unplug' in entry['problem'] for entry in self.scan(leader, follower)))
        self.connect(follower=follower)
        self.do('disconnect')
        first, second = self.scan(leader, follower)
        self.assertIn('unplug', first['problem'])
        self.assertNotIn('problem', second)

    def test_scan_finds_the_missing_arm(self):
        leader, follower = FakeServos(LEADER, 5.0), FakeServos(FOLLOWER, 12.0)
        self.connect(follower=follower)
        first, second = self.scan(leader, follower)
        self.assertEqual((first['role'], second['connected']), ('leader', 'follower'))

    def test_mixed_up_arms_can_be_forgotten(self):
        self.settings.set('rest', {'kept': 1})
        self.connect(follower=FakeServos(LEADER, 12.0))
        self.do('disconnect')
        leader = FakeServos(LEADER, 5.0)
        with self.assertRaises(control.IdentityError):
            self.do('connect', leader=leader.port)
        self.do('forget_arms')
        self.assertIn('confirm', self.do('connect', leader=leader.port))
        self.connect(leader=leader)
        self.assertEqual(self.settings.get('rest'), {'kept': 1})

    def test_a_late_answer_is_not_mistaken_for_the_next_one(self):
        follower = FakeServos(FOLLOWER, 12.0)
        arm = ServoArm(follower.port)
        self.addCleanup(arm.close)
        for late in (b'', b'\x07\x00'):                 # to a write, then to another read
            follower.answer(1, late)
            time.sleep(0.02)
            self.assertEqual(arm._get(1, arms.MIN_LIMIT, 2), 843)

    def test_two_programs_cannot_share_an_arm(self):
        follower = FakeServos(FOLLOWER, 12.0)
        self.connect(follower=follower)
        with self.assertRaisesRegex(ArmError, 'in use by another program'):
            ServoArm(follower.port)

    def test_a_program_that_does_not_lock_the_port_is_noticed(self):
        follower = FakeServos(FOLLOWER, 12.0)
        program = ('import os, sys; os.open(sys.argv[1], os.O_RDWR | os.O_NOCTTY); '
                   'print("open", flush=True); sys.stdin.read()')
        other = subprocess.Popen([sys.executable, '-c', program, follower.port],
                                 stdin=subprocess.PIPE, stdout=subprocess.PIPE)
        self.addCleanup(other.communicate)
        other.stdout.readline()
        self.refuses('in use by another program', 'connect', follower=follower.port)

    def test_no_permission_is_explained(self):
        error = arms.serial.SerialException(13, 'could not open port: [Errno 13] Permission denied')
        with mock.patch.object(arms.PortHandler, 'openPort', side_effect=error):
            self.refuses('dialout', 'connect', follower='/dev/ttyACM0')

    def test_pulled_cable_does_not_kill_the_loop(self):
        import termios
        leader, follower = FakeServos(LEADER, 5.0), FakeServos(FOLLOWER, 12.1)
        self.connect(leader=leader, follower=follower)
        self.do('follow')
        self.wait('following')
        port = self.control.sides['follower'].arm._handler.ser
        gone = termios.error(6, 'Device not configured')     # what pyserial lets through
        with mock.patch.object(port, 'flush', side_effect=gone), \
                mock.patch.object(port, 'reset_input_buffer', side_effect=gone):
            self.wait('limp', 2)
        self.assertIn('Lost the follower. Check its USB cable', self.text())
        self.assertEqual(list(self.control.snapshot['arms']), ['leader'])
        self.assertTrue(self.control._thread.is_alive())
        self.do('stop')

    def test_servo_dropping_out_freezes(self):
        leader, follower = FakeServos(LEADER, 5.0), FakeServos(FOLLOWER, 12.1)
        self.connect(leader=leader, follower=follower)
        self.do('follow')
        self.wait('following')
        leader.silent.add(4)
        self.wait('holding', 2)
        self.assertIn('leader', self.text())

    def test_missing_port(self):
        self.refuses('Could not open', 'connect', follower='/dev/nothing-here')

    def test_cable_pulled_out(self):
        arm = ServoArm(FakeServos(FOLLOWER, 12.0).port)
        arm.check()
        arm._handler.ser.close()
        with self.assertRaises(CableError):
            arm.read()


def websocket_frame(kind, data):
    mask = b'\1\2\3\4'
    return bytes([0x80 | kind, 0x80 | len(data)]) + mask + bytes(
        byte ^ mask[i % 4] for i, byte in enumerate(data))


class Server(Base):

    def test_starting_and_closing_at_once_does_not_leave_the_arm_moving(self):
        self.do('connect', practice=True)

        async def visit():
            runner = server.web.AppRunner(server.make_app(self.control))
            await runner.setup()
            site = server.web.TCPSite(runner, '127.0.0.1', 0)
            await site.start()
            port = site._server.sockets[0].getsockname()[1]
            reader, writer = await asyncio.open_connection('127.0.0.1', port)
            key = base64.b64encode(b'0' * 16).decode()
            writer.write((f'GET /live HTTP/1.1\r\nHost: localhost:{port}\r\n'
                          f'Origin: http://localhost:{port}\r\nUpgrade: websocket\r\n'
                          'Connection: Upgrade\r\nSec-WebSocket-Version: 13\r\n'
                          f'Sec-WebSocket-Key: {key}\r\n\r\n').encode())
            await reader.readuntil(b'\r\n\r\n')
            follow = json.dumps({'id': 1, 'command': 'follow'}).encode()
            writer.write(websocket_frame(1, follow) + websocket_frame(8, b'\x03\xe9'))
            await writer.drain()
            await asyncio.sleep(0.5)
            writer.close()
            await runner.cleanup()

        asyncio.run(visit())
        self.assertEqual(self.control.state, 'holding')
        self.assertIn('page that was in control closed', self.text())

    def test_other_websites_are_refused(self):
        def request(host, origin):
            return mock.Mock(host=host, headers={'Origin': origin})
        self.assertTrue(server.from_our_page(request('localhost:8101', 'http://localhost:8101')))
        for host, origin in (('localhost:8101', 'http://evil.example'), ('localhost:8101', ''),
                             ('evil.example:8101', 'http://evil.example:8101')):
            self.assertFalse(server.from_our_page(request(host, origin)))


class Setup(unittest.TestCase):

    def test_missing_ubuntu_package_is_explained(self):
        with tempfile.TemporaryDirectory() as folder, \
                mock.patch.object(start, 'PYTHON', Path(folder) / 'none'), \
                mock.patch.object(start.venv, 'create',
                                  side_effect=subprocess.CalledProcessError(1, 'ensurepip')), \
                mock.patch('sys.stdout', io.StringIO()), \
                self.assertRaisesRegex(SystemExit, 'python3-venv'):
            start.main()


class Angles(unittest.TestCase):

    def test_both_arms_can_reach_the_standard_rest_pose(self):
        for limits in (FOLLOWER, LEADER):
            cal = Calibration(dict(zip(JOINTS, limits)))
            for name, angle in arms.REST.items():
                self.assertEqual(cal.clamp(name, angle), angle, name)

    def test_matches_lerobot(self):
        cal = Calibration(dict(zip(JOINTS, FOLLOWER)))
        self.assertEqual(cal.to_angle('shoulder_pan', (843 + 3385) / 2), 0)
        self.assertAlmostEqual(cal.to_angle('shoulder_pan', 3385), 1271 * 360 / 4095)
        self.assertAlmostEqual(cal.to_angle('gripper', 3272), 100)
        for name in JOINTS:
            self.assertEqual(cal.to_step(name, cal.to_angle(name, 2000)), 2000)


if __name__ == '__main__':
    unittest.main()
