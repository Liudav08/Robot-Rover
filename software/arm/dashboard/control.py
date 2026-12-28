"""Decides what the arms do. Runs in its own thread, which is the only one that uses the arms.

States:
  off         no arm connected
  limp        connected, motors off, arms move freely by hand
  matching    follower easing towards the leader before it follows at full pace
  following   follower mirrors the leader
  returning   connected arms moving to the rest position
  holding     motors on, staying still
"""

import json
import logging
import queue
import threading
import time
from concurrent.futures import Future
from pathlib import Path

from arms import (BODY, JOINTS, NAMES, REST, ArmError, CableError, ServoArm, SimArm, listed,
                  usb_ports)

log = logging.getLogger('dashboard')

LOOP_RATE = 50                                        # times a second
SPEEDS = {'slow': 30, 'normal': 90, 'fast': 240}      # degrees per second
MATCH_SPEED = 30
RETURN_SPEED = 30
GRIPPER_PACE = 1.5            # gripper percent per degree of the speeds above

# Motor strength, 0 to 1000. The follower's 700 comes from slider_arm.py, and its gripper's
# 500 from LeRobot. The leader's is a PLACEHOLDER: nobody has measured what it needs at 5 V.
FOLLOWER_STRENGTH = {**dict.fromkeys(BODY, 700), 'gripper': 500}
LEADER_STRENGTH = dict.fromkeys(JOINTS, 500)

# Voltage tells the arms apart: the leader's servos run from 5 V and 12 V destroys them
LEADER_MAX_VOLTS = 9.0
FOLLOWER_MIN_VOLTS, FOLLOWER_MAX_VOLTS = 9.0, 13.0
HOT = 60                      # degrees C, shown as a warning

# A joint counts as blocked when it is this many degrees behind, and barely moving, for this
# many seconds. The second rule catches a joint pushing on something close to its goal.
# PLACEHOLDERS until tried on the real arm. The gripper is left out so it can grip things.
BLOCKED_GAP, BLOCKED_TIME = 12, 0.7
PUSHING_GAP, PUSHING_TIME = 6, 3.0
BLOCKED_SPEED = 5             # degrees per second
MAX_LEAD = 30                 # never ask for a position further than this from the real one

MISSES_TO_FREEZE = 5          # failed readings in a row
LONGEST_PAUSE = 1.0           # seconds the loop may pause before it won't carry on moving by itself
STALLED_AFTER = 2.0           # seconds without an update before the page is warned

# A joint resting further past its calibrated end than this would jump when its motor came on
PAST_END = {**dict.fromkeys(BODY, 3), 'gripper': 10}

MOVING = ('matching', 'following', 'returning')


class IdentityError(ArmError):
    """An arm isn't the one expected. The page offers to forget which arm is which."""


class Settings:
    """Small JSON file next to the program: a saved rest position and which arm is which."""

    def __init__(self, path):
        self.path = Path(path)
        try:
            self.data = json.loads(self.path.read_text())
        except (OSError, ValueError):
            self.data = {}

    def get(self, key):
        return self.data.get(key)

    def set(self, key, value):
        self.data[key] = value
        self.path.write_text(json.dumps(self.data, indent=2) + '\n')


class Side:
    """One connected arm and everything known about it right now."""

    def __init__(self, role, arm):
        self.role = role
        self.arm = arm
        self.on = False            # should the motors be on?
        self.set_up = False        # have we set strength and speed since they came on?
        self.goal = {}             # last position sent
        self.reading = None
        self.angles = {}           # last known, also for joints that stopped answering
        self.silent = {}           # joint -> readings in a row it has missed
        self.speed = dict.fromkeys(JOINTS, 0.0)
        self.blocked = dict.fromkeys(BODY, 0.0)    # seconds each joint has looked blocked
        self.pushing = dict.fromkeys(BODY, 0.0)

    def update(self, dt):
        """Take a reading. Returns False if any joint didn't answer."""
        reading = self.arm.read()
        self.silent = {name: self.silent.get(name, 0) + 1 for name in reading.missing}
        self.reading = reading
        for name, angle in reading.angles.items():
            if name in self.angles:
                change = (angle - self.angles[name]) / max(dt, 0.001)
                self.speed[name] += (change - self.speed[name]) * min(1, dt / 0.1)
            self.angles[name] = angle
        return not reading.missing

    def lost_joints(self):
        """Joints that have been silent for too long to keep moving."""
        return [name for name, misses in self.silent.items() if misses >= MISSES_TO_FREEZE]

    def blocked_joint(self, dt):
        for name in BODY:
            gap = abs(self.goal[name] - self.angles[name])
            still = abs(self.speed[name]) < BLOCKED_SPEED
            self.blocked[name] = self.blocked[name] + dt if still and gap > BLOCKED_GAP else 0.0
            self.pushing[name] = self.pushing[name] + dt if still and gap > PUSHING_GAP else 0.0
            if self.blocked[name] > BLOCKED_TIME or self.pushing[name] > PUSHING_TIME:
                return name
        return None

    def hold_here(self):
        """Stop where it is. The gripper keeps its goal, so it doesn't drop what it's holding."""
        for name in BODY:
            self.goal[name] = self.angles[name]
        self.arm.move(self.goal)

    def check_ends(self):
        """Refuse to turn on a motor that would jump back into its calibrated range."""
        for name in JOINTS:
            past = self.arm.calibration.past_end(name, self.angles[name])
            if past > PAST_END[name]:
                unit = '%' if name == 'gripper' else '°'
                raise ArmError(
                    f'The {self.role}\'s {NAMES[name]} is {past:.0f}{unit} '
                    'past the end of its calibrated range, so it would jump. Move it back by hand '
                    '(turn motors off first if they\'re on), then try again.')

    def motors_on(self, strength):
        if not (self.on and self.set_up) or self.reading.off:
            self.goal = dict(self.angles)
            self.on = True         # set first: if this fails halfway, some motors are on
            self.arm.hold(self.goal, strength)
            self.set_up = True
        self.blocked = dict.fromkeys(BODY, 0.0)
        self.pushing = dict.fromkeys(BODY, 0.0)

    def motors_off(self):
        """Returns the joints that didn't answer, so may still be on."""
        unsure = self.arm.motors_off()
        self.on = self.set_up = False
        return unsure


class Controller:

    def __init__(self, settings, open_arm=ServoArm):
        self.settings = settings
        self.open_arm = open_arm
        self.sides = {}               # 'leader' and 'follower', when connected
        self.state = 'off'
        self.speed = 'slow'
        self.practice = False
        self.message = None
        self.plan = None              # the move to the rest position in progress
        self.roll_turns = 0           # full turns of the leader's wrist, see _leader_target
        self.last_roll = None
        self.rate = 0.0
        self.snapshot = {}
        self._last_update = time.monotonic()
        self._message_id = 0
        self._commands = queue.Queue()
        self._running = True
        self._publish()
        self._thread = threading.Thread(target=self._run, daemon=True)

    # Called from other threads

    def start(self):
        self._thread.start()

    def call(self, command, **options):
        """Run a command in the control thread. Returns a Future with its result."""
        future = Future()
        self._commands.put((command, options, future))
        return future

    def stalled(self):
        """True if the control thread died, or hung while the arms were moving."""
        if not self._running:
            return False
        late = time.monotonic() - self._last_update > STALLED_AFTER
        return not self._thread.is_alive() or (late and self.snapshot['state'] in MOVING)

    def shut_down(self):
        """Freeze and stop. Motors that are on stay on, so a raised arm doesn't fall."""
        self._running = False
        self._thread.join(timeout=3)
        return any(side.on and not side.arm.simulated for side in self.sides.values())

    # The loop

    def _run(self):
        last = due = time.monotonic()
        while self._running:
            start = time.monotonic()
            dt, last = start - last, start
            self.rate += (1 / max(dt, 0.001) - self.rate) * 0.05
            # Nothing may end this loop: without it, Stop does nothing
            for step in (lambda: self._check_pause(dt), self._run_commands,
                         lambda: self._tick(min(dt, 0.1)), self._publish):
                try:
                    step()
                except Exception as error:
                    self._failed(error)
            due = max(due + 1 / LOOP_RATE, time.monotonic())     # don't rush to catch up
            time.sleep(max(0.0, due - time.monotonic()))
        self._freeze()
        for side in self.sides.values():
            side.arm.close()

    def _run_commands(self):
        while True:
            try:
                command, options, future = self._commands.get_nowait()
            except queue.Empty:
                return
            try:
                result = getattr(self, f'do_{command}')(**options)
            except Exception as error:
                if not isinstance(error, ArmError):     # a refusal is fine, a bug is not
                    log.exception('Command %s failed', command)
                    self._freeze()
                if self.state not in MOVING:
                    self._settle()
                future.set_exception(error)
            else:
                future.set_result(result)

    def _check_pause(self, dt):
        """After a long pause the leader may be anywhere, so don't pick up where it left off."""
        if dt > LONGEST_PAUSE and self.state in MOVING:
            self._freeze()
            self._say('error', f'Frozen: the program paused for {dt:.0f} seconds. '
                               'Start again when you\'re ready.')

    def _tick(self, dt):
        all_fresh = True
        for side in list(self.sides.values()):
            try:
                all_fresh &= side.update(dt)
            except CableError:
                self._lost(side)
                return
        for side in self.sides.values():
            if self.state in MOVING and side.lost_joints():
                self._freeze()
                self._say('error', f'Frozen: the {side.role}\'s {listed(side.lost_joints())} '
                                   'stopped answering. Check the servo cables.')
            answering = len(side.reading.angles)
            if side.on and side.reading.off and self._switched_off(side):
                return
            if not side.on and len(side.reading.off) < answering:
                side.on = True           # a motor we thought was off is on, so show the truth
                self._settle()
        if self.state not in MOVING or not all_fresh:
            return                       # when moving, leave the last goals alone until it answers
        if self.state == 'returning':
            self._return_step(dt)
        else:
            self._follow_step(dt)
        for side in self.sides.values():
            joint = side.blocked_joint(dt) if side.on and self.state in MOVING else None
            if joint:
                self._freeze()
                self._say('error', f'Frozen: {NAMES[joint]} on the {side.role} is blocked. '
                                   'Clear it, then start again.')
                return

    def _follow_step(self, dt):
        follower = self.sides['follower']
        target = self._leader_target()
        pace = MATCH_SPEED if self.state == 'matching' else SPEEDS[self.speed]
        for name in JOINTS:
            step = pace * dt * (GRIPPER_PACE if name == 'gripper' else 1)
            goal = follower.goal[name]
            goal += max(-step, min(step, target[name] - goal))
            if name in BODY:
                now = follower.angles[name]
                goal = max(now - MAX_LEAD, min(now + MAX_LEAD, goal))
            follower.goal[name] = goal
        follower.arm.move(follower.goal)
        if self.state == 'matching' and all(
                abs(target[name] - follower.goal[name]) < 3 for name in JOINTS):
            self.state = 'following'

    def _leader_target(self):
        """The leader's pose, limited to what the follower can safely reach.

        The leader's wrist can turn past 180 degrees, where its reading jumps to -180. Without
        counting turns, the follower would spin all the way round the other way.
        """
        leader, follower = self.sides['leader'], self.sides['follower']
        angles = dict(leader.angles)
        roll = angles['wrist_roll']
        if self.last_roll is not None:
            if roll - self.last_roll > 180:
                self.roll_turns -= 1
            elif roll - self.last_roll < -180:
                self.roll_turns += 1
        self.last_roll = roll
        angles['wrist_roll'] = roll + 360 * self.roll_turns
        return {name: follower.arm.calibration.clamp(name, angles[name]) for name in JOINTS}

    def _return_step(self, dt):
        plan = self.plan
        plan['elapsed'] += dt
        part = min(1.0, plan['elapsed'] / plan['length'])
        ease = part * part * (3 - 2 * part)          # starts and stops gently
        for role, (begin, end) in plan['paths'].items():
            side = self.sides[role]
            side.goal = {n: begin[n] + (end[n] - begin[n]) * ease for n in JOINTS}
            side.arm.move(side.goal)
        if part < 1:
            return
        gaps = {(role, name): abs(end[name] - self.sides[role].angles[name])
                for role, (_, end) in plan['paths'].items() for name in BODY}
        role, name = worst = max(gaps, key=gaps.get)
        if gaps[worst] > 5 and plan['elapsed'] < plan['length'] + 1.5:
            return                                   # give it a moment to settle
        self.state, self.plan = 'holding', None
        if gaps[worst] > 5:
            for side in self.sides.values():
                side.hold_here()                     # don't keep pushing for the last bit
            self._say('warning', f'Nearly there: {NAMES[name]} on the {role} is '
                                 f'{gaps[worst]:.0f}° off its rest position.')
        else:
            self._say('good', 'At the rest position. Motors are holding.')

    # When things go wrong

    def _freeze(self):
        """Stop every arm where it is and keep holding."""
        for side in self.sides.values():
            if side.on and side.goal:
                try:
                    side.hold_here()
                except Exception as error:           # the other arm still has to stop
                    log.warning('Could not freeze the %s: %s', side.role, error)
        self.plan = None
        if self.state in MOVING:
            self.state = 'holding'

    def _switched_off(self, side):
        """A motor that should be on is off, usually because its power blinked."""
        off = side.reading.off
        if len(off) < len(side.reading.angles):
            if self.state in MOVING:
                self._freeze()
                self._say('error', f'Frozen: {listed(off)} on the '
                                   f'{side.role} switched off. Hold the arm, then turn motors off.')
                return True
            return False
        side.on = side.set_up = False
        self._freeze()
        self._settle()
        self._say('error', f'The {side.role} lost power, so its motors are off. '
                           'It stays off until you start it again.')
        return True

    def _lost(self, side):
        was_on = side.on
        side.arm.close()
        del self.sides[side.role]
        self._freeze()
        self._settle()
        self._say('error', f'Lost the {side.role}. Check its USB cable, then connect it again.' +
                  (' It may still be holding its position.' if was_on else ''))

    def _failed(self, error):
        if not isinstance(error, ArmError):
            log.error('Control loop error', exc_info=error)
        self._freeze()
        text = f'Frozen: {error}'
        if not self.message or self.message['text'] != text:     # it may repeat 50 times a second
            self._say('error', text)

    def _settle(self):
        """Pick the resting state that matches which motors are on."""
        self.plan = None
        self.state = ('off' if not self.sides else
                      'holding' if any(side.on for side in self.sides.values()) else 'limp')

    # Commands from the page

    def do_scan(self):
        """List the USB ports and work out which arm is on each. Only reads."""
        ports = usb_ports()
        ours = {side.arm.port: role for role, side in self.sides.items()}
        for entry in ports:
            if entry['port'] in ours:
                entry['connected'] = ours[entry['port']]
            elif entry['servo_board'] and self.state not in MOVING:
                self._identify(entry)    # other boards could be the LiDAR or the STM32
        # A leader that has never been connected looks like a follower when it's on 12 V
        high = [entry for entry in ports if (entry.get('volts') or 0) >= LEADER_MAX_VOLTS]
        if len(high) + ('follower' in self.sides and not self.practice) > 1:
            for entry in high:
                if not entry['known']:
                    entry['problem'] = ('Two arms are getting about 12 V. If this one is the '
                                        'leader, unplug its power now: 12 V destroys its servos.')
        return ports

    def _identify(self, entry):
        arm = None
        try:
            arm = self.open_arm(entry['port'])
            entry['volts'] = arm.read_volts()
            if entry['volts'] is None:
                raise ArmError('No answer. Is the arm\'s power supply on?')
            entry['role'] = 'follower' if entry['volts'] >= LEADER_MAX_VOLTS else 'leader'
            entry['known'] = False
            arm.check()
            for role in ('leader', 'follower'):
                if self._is_known(role, arm):
                    entry['role'], entry['known'] = role, True
            self._check_voltage(entry['role'], arm, entry['volts'])
        except ArmError as error:
            entry['problem'] = str(error)
            entry['identity'] = isinstance(error, IdentityError)
        finally:
            if arm:
                arm.close()

    def do_connect(self, leader=None, follower=None, practice=False, confirmed=False):
        """Connect one or both arms, or the missing one. Only reads, so nothing moves or drops.

        An arm that hasn't been used before is only connected once the user has confirmed which
        one it is. Until then this returns {'confirm': [...]}, because voltage alone can't tell
        a follower from a leader that's wrongly on 12 V.
        """
        if self.state in MOVING:
            raise ArmError('Press Stop before connecting an arm.')
        wanted = {'leader': leader, 'follower': follower}
        if practice:
            wanted = {'leader': 'practice', 'follower': 'practice'}
        wanted = {role: port for role, port in wanted.items() if port}
        if not wanted:
            raise ArmError('Choose a port for at least one arm.')
        if self.sides and (practice or self.practice or set(wanted) & set(self.sides)):
            raise ArmError('Already connected. Disconnect first.')
        if not practice and len(set(wanted.values())) < len(wanted):
            raise ArmError('Both arms are set to the same port.')
        new, unknown = {}, []
        try:
            for role, port in wanted.items():
                arm = SimArm(role) if practice else self.open_arm(port)
                side = new[role] = Side(role, arm)
                arm.check()
                volts = arm.read_volts()
                self._check_voltage(role, arm, volts)
                if not practice and not self._is_known(role, arm):
                    unknown.append({'role': role, 'port': port, 'volts': volts})
                for _ in range(5):
                    if side.update(0.02):
                        break
                if not side.angles:
                    raise ArmError(f'The {role} answers only some of the time. Check its cables.')
        except Exception:
            for side in new.values():
                side.arm.close()
            raise
        if unknown and not confirmed:
            for side in new.values():
                side.arm.close()
            return {'confirm': unknown}
        for side in new.values():
            side.on = len(side.reading.off) < len(side.reading.angles)
            side.goal = dict(side.angles)
        self.sides.update(new)
        self.practice, self.speed = practice, 'slow'
        self._remember(new)
        self._settle()
        silent = [f'{listed(side.silent)} on the {role}'
                  for role, side in new.items() if side.silent]
        if silent:
            self._say('warning', f'Connected, but {" and ".join(silent)} is not answering. '
                                 'Check the servo cables.')
        elif any(side.on for side in new.values()):
            self._say('warning', 'Connected. Some motors were already on, and are still holding.')
        else:
            self._say('good', 'Connected. Its motors are off.' if len(new) == 1 else
                      'Connected. Motors are off, so you can move the arms by hand.')
        return None

    def _remember(self, new):
        """Save which arm is which, to recognize them next time."""
        if self.practice:
            return
        known = dict(self.settings.get('arms') or {})
        for role, side in new.items():
            fingerprint = side.arm.calibration.fingerprint()
            if fingerprint:
                known[role] = fingerprint
        if known != self.settings.get('arms'):
            self.settings.set('arms', known)

    def do_forget_arms(self):
        """Forget which arm is which, for when they were mixed up. Keeps the rest position."""
        self.settings.set('arms', {})

    def do_disconnect(self):
        if any(side.on for side in self.sides.values()):
            raise ArmError('Turn the motors off before disconnecting.')
        for side in self.sides.values():
            side.arm.close()
        self.sides, self.message = {}, None
        self._settle()

    def do_follow(self):
        self._need('leader', 'follower')
        if self.state in MOVING:
            raise ArmError('Already moving. Press Stop first.')
        leader, follower = self.sides['leader'], self.sides['follower']
        follower.check_ends()
        if leader.on and leader.motors_off():
            raise ArmError('Could not turn the leader\'s motors off. Check its cables.')
        follower.motors_on(FOLLOWER_STRENGTH)
        self.roll_turns, self.last_roll = 0, None
        self.state, self.message = 'matching', None

    def do_go_to_rest(self):
        self._need(*self.sides)
        if self.state in MOVING:
            raise ArmError('Already moving. Press Stop first.')
        pose, paths = self._rest_pose(), {}
        for side in self.sides.values():
            side.check_ends()                    # check both before turning either on
        for role, side in self.sides.items():
            side.motors_on(FOLLOWER_STRENGTH if role == 'follower' else LEADER_STRENGTH)
            end = {name: side.arm.calibration.clamp(name, pose[name]) for name in JOINTS}
            paths[role] = (dict(side.goal), end)
        furthest = max(abs(end[n] - begin[n]) for begin, end in paths.values() for n in JOINTS)
        # The eased move peaks at 1.5 times its average speed
        self.plan = {'paths': paths, 'elapsed': 0.0,
                     'length': max(0.5, 1.5 * furthest / RETURN_SPEED)}
        self.state, self.message = 'returning', None

    def do_stop(self):
        """Freeze. Always allowed, and does nothing when nothing is moving."""
        if self.state in MOVING:
            self._freeze()
            self._say('warning', 'Stopped. Motors are on and holding.')

    def do_motors_off(self):
        errors, unsure = [], []
        self.plan = None
        for role, side in self.sides.items():
            try:
                unsure += [f'{NAMES[name]} on the {role}' for name in side.motors_off()]
            except ArmError as error:
                errors.append(f'{role.capitalize()}: {error}')
        self._settle()
        if errors:
            raise ArmError(' '.join(errors) + ' Its motors may still be on. '
                           'Unplug its power to be sure.')
        if unsure:
            self._say('warning', f'Motors are off, but {", ".join(unsure)} did not answer and may '
                                 'still be on. Unplug the arm\'s power to be sure.')
        else:
            self._say('good', 'Motors are off. You can move the arms by hand.')

    def do_set_speed(self, speed):
        if speed not in SPEEDS:
            raise ArmError('Unknown speed.')
        self.speed = speed

    def do_save_rest(self):
        if not self.sides:
            raise ArmError('Connect an arm first.')
        if self.state in MOVING:
            raise ArmError('Press Stop before saving a position.')
        side = self.sides.get('follower') or self.sides['leader']
        if side.silent:
            raise ArmError(f'Not saved: {listed(side.silent)} on the {side.role} is not answering.')
        self.settings.set(self._rest_key(), {n: round(a, 1) for n, a in side.angles.items()})
        self._say('good', f'Saved the {side.role}\'s pose as the rest position for both arms.')

    def do_reset_rest(self):
        self.settings.set(self._rest_key(), None)
        self._say('good', 'Using the standard rest position again.')

    def do_page_closed(self):
        if self.state in MOVING:
            self._freeze()
            self._say('warning', 'Frozen: the page that was in control closed or lost connection.')

    # Helpers

    def _need(self, *roles):
        """Refuse to turn motors on unless each arm is present, calibrated and answering."""
        if not roles:
            raise ArmError('Connect an arm first.')
        for role in roles:
            side = self.sides.get(role)
            if not side:
                raise ArmError(f'The {role} is not connected.')
            problem = side.arm.calibration.problem()
            if problem:
                raise ArmError(f'{role.capitalize()}: {problem}')
            if side.silent:
                raise ArmError(f'The {role}\'s {listed(side.silent)} is not answering. '
                               'Check the servo cables.')
            self._check_voltage(role, side.arm, side.reading.volts)

    def _is_known(self, role, arm):
        known = self.settings.get('arms') or {}
        return not arm.simulated and arm.calibration.matches(known.get(role))

    def _check_voltage(self, role, arm, volts):
        """Refuse an arm in the wrong place or on the wrong supply."""
        if volts is None:
            raise ArmError(f'Could not read the {role}\'s voltage. Try again.')
        if volts >= LEADER_MAX_VOLTS and (role == 'leader' or self._is_known('leader', arm)):
            raise IdentityError(self._leader_danger(volts))
        if role == 'leader' and self._is_known('follower', arm):
            raise IdentityError('That port is the follower arm. Swap the two ports.')
        if role == 'follower':
            if self._is_known('leader', arm):
                raise IdentityError('That port is the leader arm. Swap the two ports.')
            if not FOLLOWER_MIN_VOLTS <= volts <= FOLLOWER_MAX_VOLTS:
                raise ArmError(f'The follower is getting {volts:.1f} V but needs about 12 V. '
                               'If this is really the leader, swap the two ports.')

    @staticmethod
    def _leader_danger(volts):
        return (f'Unplug the leader\'s power now. It is getting {volts:.1f} V, and its servos '
                'are the 5 V type. If this is really the follower, swap the two ports.')

    def _rest_key(self):
        return 'practice_rest' if self.practice else 'rest'

    def _rest_pose(self):
        saved = self.settings.get(self._rest_key())
        return saved if saved and set(saved) == set(JOINTS) else REST

    def _say(self, level, text):
        self._message_id += 1
        self.message = {'id': self._message_id, 'level': level, 'text': text}

    def _publish(self):
        """Build a fresh copy of everything the page shows."""
        arms = {}
        for role, side in self.sides.items():
            volts = side.reading.volts
            arms[role] = {
                'port': side.arm.port,
                'on': side.on,
                'silent': [n for n, misses in side.silent.items() if misses >= MISSES_TO_FREEZE],
                'switched_off': side.reading.off if side.on else [],
                'angles': {n: round(a, 2) for n, a in side.angles.items()},
                'temps': side.reading.temps,
                'hot': [n for n, t in side.reading.temps.items() if t >= HOT],
                'volts': volts,
                'volts_ok': (volts is None or volts < LEADER_MAX_VOLTS if role == 'leader' else
                             volts is None or
                             FOLLOWER_MIN_VOLTS <= volts <= FOLLOWER_MAX_VOLTS),
                'ranges': {n: [round(v, 1) for v in side.arm.calibration.safe_range(n)]
                           for n in side.arm.calibration.limits},
                'calibrated': side.arm.calibration.problem() is None,
            }
        self.snapshot = {
            'state': self.state, 'practice': self.practice, 'speed': self.speed,
            'arms': arms, 'rate': round(self.rate) if arms else 0,
            'rest': self._rest_pose(),
            'rest_saved': bool(self.settings.get(self._rest_key())),
            'message': self.message,
        }
        self._last_update = time.monotonic()
