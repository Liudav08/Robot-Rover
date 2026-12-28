# Arm dashboard

A webpage for checking the SO-101 arms and teleoperating the follower with the leader. It shows both arms in 3D, every joint angle, the wrist camera, and whether each servo, power supply and cable is working.

It runs on Mac, Windows and Linux. It doesn't need ROS or LeRobot, but both arms must already be [calibrated with LeRobot](https://huggingface.co/docs/lerobot/so101).

## Start it

You need Python 3.10 or newer. On Ubuntu, also run `sudo apt install python3-venv` once. From this folder:

```bash
python3 start.py
```

On Windows, use `python start.py`. The first run takes about a minute to install what it needs into `.venv` here. Then the page opens at <http://localhost:8101>. Press Ctrl+C in the terminal to stop.

**Without the arms:** choose **Practice without arms** to try everything on simulated ones.

## Connect

1. Close anything else using the arms, such as LeRobot or the ROS nodes. Only one program can use a USB port at a time.
2. Plug in the power, then the USB cable, for each arm. **The leader uses 5 V and the follower 12 V. Never swap them: 12 V destroys the leader's servos.** The plugs are the same.
3. Open the page. It finds each arm by its voltage. Press **Connect**.
4. The first time, it asks you to confirm which arm is which. **Check before you agree:** voltage can't tell the follower from a leader that's wrongly on 12 V. After that it recognizes each arm by its calibration.
5. Press **Turn on camera** and pick the wrist camera. The page remembers your choice and rotation.

Connecting only reads the arms. No motor turns on or off, and calibration is never changed. If one arm drops out, press **Connect leader** or **Connect follower** to bring it back while the other keeps holding.

An arm still connects if some of its servos don't answer, so you can see which ones work. It won't move until all six do.

## Reading the page

- **3D view:** the follower is orange and the leader is a blue ghost, which fades out when the two match. Drag to turn it and double-click to reset it.
- **Joints:** the big number is how far apart the arms are, or the angle if only one is connected. Below it are each arm's angle and servo temperature. A temperature turns red at 60 °C.
- **Checks:** the line at the bottom says "All good" and opens by itself when something is wrong. Click it for power readings, update rate and camera speed.

## Controls

| Control | What it does |
| --- | --- |
| Follow leader | The follower eases to the leader's pose at 30°/s, then mirrors it at the chosen speed |
| Stop, or the space bar | Replaces **Follow leader** while the arms move. Freezes the arms where they are, with motors on. Space never presses any other button |
| Go to rest | Folds both arms up just above the table at up to 30°/s, then holds. The leader's motors turn on too, so let go of it |
| Save pose as rest | Uses the follower's current pose as the rest position for both arms instead. **Use standard rest** undoes it |
| Motors off | Stops first if anything is moving, then asks. Both arms go limp and **drop**, so hold them first |
| Speed | Slow 30, Normal 90 or Full 240 degrees a second. Resets to Slow each time you connect |

The standard rest position needs no setup, because calibration puts zero in the middle of each joint's range on every arm. There's no official one for the SO-101, so it's based on [MuJoCo Menagerie's](https://github.com/google-deepmind/mujoco_menagerie/tree/main/trs_so_arm100) for the SO-100. In simulation the follower's path touched the table from about 1 in 25 random poses. If the gripper is low and far out, lift it first. The leader's handle isn't in that check.

**Stop is not an emergency stop.** It relies on the laptop and USB cable working. To cut power for certain, unplug the 12 V supply, and expect the arm to drop.

## When it freezes by itself

The arms stop and hold if a joint is blocked, any servo stops answering, the program pauses for over a second, or the page that started the motion closes. If an arm loses power, its motors stay off until you start it again. If a USB cable comes out, that arm keeps holding its last position.

If the page says **Not responding**, Stop may not work. Hold the follower and unplug its 12 V supply.

## First run on the real arms

So far this has only been tested on simulated arms and servos. Go through this in order, with someone ready to unplug the 12 V supply.

1. Connect the follower alone. Move each joint by hand and check that the 3D arm moves the same way.
2. Do the same with the leader. Click **All good** and check the power readings are about 12 V and 5 V.
3. Put both arms in a similar pose. Choose Slow, then **Follow leader**. Move one joint at a time.
4. Press space while it's moving. It should stop straight away and hold.
5. With the space around both arms clear, press **Go to rest**. Check that the follower's gripper and the leader's handle both stay clear of the table. If not, pose the follower by hand and press **Save pose as rest**.
6. Close the page while following. The follower should freeze.
7. With the follower resting on the table and following, unplug the leader's USB cable. The follower should freeze and the page should say it lost the leader. Reconnect it. Then do the same with the follower's cable.
8. Only then try Normal and Full.

These values near the top of [control.py](control.py) are placeholders until this is done: `LEADER_STRENGTH`, and the `BLOCKED_` and `PUSHING_` values. If the leader can't reach the rest position, its strength is too low. If an arm freezes with nothing in the way, raise `BLOCKED_GAP` if it happens quickly, or `PUSHING_GAP` if it takes about 3 seconds.

## Problems

| Problem | Try |
| --- | --- |
| No arms found | Check both USB cables and that both jumpers on each servo board are on **B** |
| No servos answered | The arm's power supply is off or unplugged |
| No answer from one joint | Reseat the servo cable going into that joint. The ones after it depend on it too |
| Port in use | Close LeRobot, other dashboards and serial monitors |
| No permission to use the port (Linux) | Run `sudo usermod -aG dialout $USER`, then log out and back in |
| Past the end of its calibrated range | With motors off, move that joint back by hand. If it keeps happening, recalibrate with LeRobot, moving each joint all the way both ways |
| It says an arm is the other one | If you're sure it's wrong, press **Forget which arm is which**. Your rest position is kept |
| Camera blocked | Allow it in the browser's address bar. On a Mac, also in System Settings > Privacy & Security > Camera |
| Port 8101 already in use | The dashboard is probably running already, so open <http://localhost:8101>. If something else is using it, run `python3 start.py --port 8102` |

## Files

| File | Contents |
| --- | --- |
| `start.py` | Installs what's needed, then runs `server.py` |
| `server.py` | Serves the page. Only reachable from the same computer |
| `control.py` | Decides what the arms do, including every safety rule |
| `arms.py` | Talks to the real servos, or simulates them |
| `web/` | The page. `web/vendor/` is three.js 0.188.0 (MIT license) |
| `web/model/` | The arm model |
| `settings.json` | Your saved rest position and which arm is which. Made on each laptop, not shared |

The model comes from [SO-ARM100](https://github.com/TheRobotStudio/SO-ARM100) at commit `141aea7` (Apache 2.0). Its meshes were simplified from 16 MB to 3 MB, so use the originals for printing or measuring.

Run the tests, which need no hardware:

```bash
.venv/bin/python -m unittest discover tests
```
