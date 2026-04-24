#!/usr/bin/env python3
"""
robot_teleop.py
---------------
Main teleoperation entry point.

Run with:
    python3 robot_teleop.py

Controls (F310 in XInput mode — back switch to 'X'):
┌─────────────────────────────────────────────────────────┐
│  Left  stick  ↑↓       Forward / Backward              │
│  Left  stick  ←→       Strafe Left / Right             │
│  Right stick  ←→       Spin / Rotate                   │
│                                                         │
│  A  (green)            Arm → Position 1  (pick-up)     │
│  Y  (yellow)           Arm → Position 2  (carry)       │
│  X  (blue)             Toggle claw open / closed       │
│  Back                  Arm → Home position             │
└─────────────────────────────────────────────────────────┘

Arm speed limiting
------------------
ARM_DURATION is the number of milliseconds the servo takes to reach its
target.  A larger value = slower, smoother, safer movement.

  600 ms  → fast   (testing / confident you know the pose is safe)
  1200 ms → medium (good default for normal use)
  2000 ms → slow   (maximum caution, unfamiliar poses)

Arm buttons are edge-detected (fire once per press, not every frame).
This is important: re-sending a move command every tick resets the
servo's internal countdown, causing it to stutter and stall mid-move.
"""

import time
import sys

from unified_robot import UnifiedRobot
from gamepad_control import GamepadControl, RobotCmds


# ─────────────────────────────────────────────
#  Tunable constants  ← edit these
# ─────────────────────────────────────────────

LOOP_HZ    = 20      # main loop rate (Hz)
DRIVE_GAIN = 80      # max motor speed 0-100; lower = less twitchy

# Servo IDs
JOINT_IDS = [2, 3, 4, 5, 6]
CLAW_ID   = 1

# ── Arm speed limits (milliseconds) ───────────────────────────────────
# Increase these to make movements slower and safer.
# The servo internally interpolates from its current position to the
# target over this duration — you never get a sudden snap.

ARM_DURATION      = 1200   # preset moves  (A / Y / Back buttons)
CLAW_DURATION     = 800    # claw open/close (shorter is fine, low load)

# ── Arm poses: list of (servo_id, pulse) ──────────────────────────────
# Pulse range 0-1000.  500 ≈ neutral / 0°.

ARM_HOME = [
    (2, 500),
    (3, 500),
    (4, 750),
    (5, 400),
    (6, 500),
]

ARM_POSITION_1 = [      # pick-up pose
    (2, 500),
    (3, 350),
    (4, 800),
    (5, 400),
    (6, 500),
]

ARM_POSITION_2 = [      # carry pose
    (2, 500),
    (3, 750),
    (4, 500),
    (5, 700),
    (6, 500),
]

CLAW_OPEN_PULSE  = 600
CLAW_CLOSE_PULSE = 300


# ─────────────────────────────────────────────
#  Mecanum drive mixer
# ─────────────────────────────────────────────

def mecanum_speeds(
    vx: float,
    vy: float,
    vrot: float,
    gain: float = DRIVE_GAIN,
) -> tuple[float, float, float, float]:
    """
    Mix normalised joystick values into four mecanum wheel speeds.

    Wheel layout (top view):
        m1 FL ──── FR m2
        m3 BL ──── BR m4

    Args:
        vx:   forward/back  (-1 … +1,  +1 = forward)
        vy:   strafe        (-1 … +1,  +1 = right)
        vrot: spin          (-1 … +1,  +1 = clockwise)
        gain: output scale (driver units 0-100)

    Returns:
        (m1, m2, m3, m4)
    """
    fl =  vx - vy - vrot
    fr =  vx + vy + vrot
    bl =  vx + vy - vrot
    br =  vx - vy + vrot

    peak = max(abs(fl), abs(fr), abs(bl), abs(br), 1.0)
    return tuple(v / peak * gain for v in (fl, fr, bl, br))


# ─────────────────────────────────────────────
#  Arm helper
# ─────────────────────────────────────────────

def move_arm(robot: UnifiedRobot, pose: list[tuple[int, int]], duration: int = ARM_DURATION) -> None:
    """
    Send all joints in a pose to their targets over `duration` milliseconds.
    Returns immediately — the servos move in the background on their own timers.
    Never call this in a tight loop without edge detection or you'll reset the
    timer every tick and the arm will stutter instead of glide.
    """
    for servo_id, pulse in pose:
        robot.set_servo(servo_id, pulse, duration)


# ─────────────────────────────────────────────
#  Button edge detector
# ─────────────────────────────────────────────

class EdgeDetector:
    """
    Fires True for exactly one loop tick when a boolean goes False → True.
    Prevents held buttons from re-triggering every frame.

    Usage:
        ed = EdgeDetector()
        while True:
            if ed.rising(cmds.arm_pos1):
                move_arm(...)   # called once per press, not 20× per second
    """
    def __init__(self):
        self._prev: dict[str, bool] = {}

    def rising(self, key: str, value: bool) -> bool:
        fired = value and not self._prev.get(key, False)
        self._prev[key] = value
        return fired


# ─────────────────────────────────────────────
#  Main loop
# ─────────────────────────────────────────────

def main():
    print("=" * 55)
    print("  Robot Teleop  —  Logitech F310 (XInput mode)")
    print("=" * 55)
    print(f"  Arm duration : {ARM_DURATION} ms  (edit ARM_DURATION to change speed)")
    print(f"  Claw duration: {CLAW_DURATION} ms")
    print("=" * 55)

    # ── Hardware init ──────────────────────────────────────
    try:
        robot = UnifiedRobot()
    except Exception as e:
        print(f"[ERROR] Could not initialise robot: {e}")
        sys.exit(1)

    try:
        gp = GamepadControl()
    except RuntimeError as e:
        print(f"[ERROR] {e}")
        robot.close()
        sys.exit(1)

    edge = EdgeDetector()

    # ── Arm startup ────────────────────────────────────────
    print("[INFO] Moving arm to home…")
    move_arm(robot, ARM_HOME, duration=ARM_DURATION)
    # Wait for the slow home move to finish before entering the loop.
    # Add a small buffer on top of ARM_DURATION so the arm fully settles.
    time.sleep(ARM_DURATION / 1000 + 0.3)

    claw_open = True
    robot.set_servo(CLAW_ID, CLAW_OPEN_PULSE, CLAW_DURATION)
    print("[INFO] Claw: OPEN")
    print("[INFO] Ready.  Press Ctrl-C to quit.\n")

    loop_period = 1.0 / LOOP_HZ

    # ── Control loop ───────────────────────────────────────
    try:
        while True:
            t0 = time.time()

            cmds: RobotCmds = gp.get_cmds()

            # 1. Drive ─────────────────────────────────────
            m1, m2, m3, m4 = mecanum_speeds(
                -cmds.drive_y,
                -cmds.drive_x,
                cmds.drive_rot,
            )
            robot.set_drivetrain(m1, m2, m3, m4)

            # 2. Arm presets ───────────────────────────────
            # Edge-detected: command fires ONCE per button press.
            # The servo then glides to the target over ARM_DURATION ms
            # entirely on its own — no need to keep sending commands.
            if edge.rising("home", cmds.arm_home):
                print(f"[Arm] → Home  ({ARM_DURATION} ms)")
                move_arm(robot, ARM_HOME)

            elif edge.rising("pos1", cmds.arm_pos1):
                print(f"[Arm] → Position 1  ({ARM_DURATION} ms)")
                move_arm(robot, ARM_POSITION_1)

            elif edge.rising("pos2", cmds.arm_pos2):
                print(f"[Arm] → Position 2  ({ARM_DURATION} ms)")
                move_arm(robot, ARM_POSITION_2)

            # 3. Claw toggle ───────────────────────────────
            # claw_toggle is already edge-detected in GamepadControl
            if cmds.claw_toggle:
                claw_open = not claw_open
                pulse = CLAW_OPEN_PULSE if claw_open else CLAW_CLOSE_PULSE
                robot.set_servo(CLAW_ID, pulse, CLAW_DURATION)
                print(f"[Claw] → {'OPEN' if claw_open else 'CLOSED'}  ({CLAW_DURATION} ms)")

            # Rate-limit the loop
            elapsed = time.time() - t0
            spare   = loop_period - elapsed
            if spare > 0:
                time.sleep(spare)

    except KeyboardInterrupt:
        print("\n[INFO] Ctrl-C — shutting down…")

    finally:
        robot.set_drivetrain(0, 0, 0, 0)
        time.sleep(0.1)
        robot.close()
        gp.close()
        print("[INFO] Goodbye.")


if __name__ == "__main__":
    main()