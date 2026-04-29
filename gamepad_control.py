#!/usr/bin/env python3
"""
gamepad_control.py
------------------
2.4G Wireless Twin USB joystick controller input handler — threaded, lag-free.

The fix for joystick lag
-------------------------
The old approach used _do_iter() which returns a *batch* of buffered events.
If events pile up in the queue faster than the main loop reads them, you get
the "ghost movement" effect — old FORWARD events keep playing back even after
the stick is neutral.

Solution: a background thread calls inputs.get_gamepad() in a tight loop.
That function blocks until ONE event arrives and processes it immediately.
The main loop just reads a snapshot of the current physical state — there
is no queue to drain, so the robot responds in real time.

Controller setup
----------------
  • Connect 2.4G wireless USB dongle to Raspberry Pi
  • Verify detection: python3 -c "import inputs; print(inputs.devices.gamepads)"

Button layout
-------------
  Left  stick  ↑↓   Forward / Back    (always active)  — ABS_Y
  Left  stick  ←→   Strafe            (always active)  — ABS_X
  Right stick  ←→   Spin / Rotate     (always active)  — ABS_Z
  A  (green)        Arm → Position 1                   — BTN_THUMB2
  Y  (yellow)       Arm → Position 2                   — BTN_TRIGGER
  X  (blue)         Toggle claw open / closed          — BTN_TOP
  Back              Arm → Home                         — [TBD - test needed]
"""

import time
import threading
import inputs
from dataclasses import dataclass


# ─────────────────────────────────────────────
#  Command dataclass
# ─────────────────────────────────────────────

@dataclass
class RobotCmds:
    # Drivetrain  (-1.0 … +1.0)
    drive_x:   float = 0.0   # forward / back    (left stick Y)
    drive_y:   float = 0.0   # strafe left/right  (left stick X)
    drive_rot: float = 0.0   # spin              (right stick X)

    # Arm presets  (True = held this frame)
    arm_pos1: bool = False   # A button
    arm_pos2: bool = False   # Y button
    arm_home: bool = False   # Back button

    # Claw  (True = toggle fired THIS frame — edge-detected)
    claw_toggle: bool = False


# ─────────────────────────────────────────────
#  Wireless Twin USB joystick axis ranges
# ─────────────────────────────────────────────
#  Axes report values 0-255 with 128 as center:
#    0   = left/up
#    128 = center
#    255 = right/down

_AXIS_CENTER = 128
_AXIS_MAX = 255
_DEADZONE   = 0.08   # normalised — tune up if your stick drifts at rest


# ─────────────────────────────────────────────
#  Controller class
# ─────────────────────────────────────────────

class GamepadControl:
    """
    Reads a 2.4G Wireless Twin USB joystick in a background thread.
    Call get_cmds() from your main loop — always returns the current state
    with zero event-queue lag.
    """

    def __init__(self, retries: int = 10):
        self._gamepad = self._find_gamepad(retries)

        # ── Raw hardware state (written by reader thread) ──
        self._lock = threading.Lock()

        self._ax_left_x:  int = 128   # ABS_X  (0-255, 128=center)
        self._ax_left_y:  int = 128   # ABS_Y  (0-255, 128=center)
        self._ax_right_z: int = 128   # ABS_Z  (0-255, 128=center) — right stick horizontal

        self._btn_a:    bool = False  # BTN_THUMB2
        self._btn_x:    bool = False  # BTN_TOP  — claw
        self._btn_y:    bool = False  # BTN_TRIGGER
        self._btn_back: bool = False  # [BTN_BASE2]

        # ── Edge-detection state (read only from get_cmds) ──
        self._btn_x_prev: bool = False

        # ── Background reader thread ──
        self._running = True
        self._thread = threading.Thread(target=self._reader, daemon=True)
        self._thread.start()
        print("[Gamepad] Input thread started.")

    # ── Public API ────────────────────────────────────────

    def get_cmds(self) -> RobotCmds:
        """
        Returns a RobotCmds snapshot of the current controller state.
        Call this from your main loop at whatever rate you like — it will
        always reflect the *latest* physical position of every stick/button.
        """
        with self._lock:
            ax_lx    = self._ax_left_x
            ax_ly    = self._ax_left_y
            ax_rz    = self._ax_right_z
            btn_a    = self._btn_a
            btn_x    = self._btn_x
            btn_y    = self._btn_y
            btn_back = self._btn_back

        # Normalise axes (0-255 range to -1.0…+1.0) and apply deadzone
        # Center is at 128, so subtract 128 then divide by 127 to get -1…+1 range
        drive_x   = self._deadzone(-(ax_ly - _AXIS_CENTER) / 127.0)   # invert Y: push up = positive
        drive_y   = self._deadzone( (ax_lx - _AXIS_CENTER) / 127.0)
        drive_rot = self._deadzone( (ax_rz - _AXIS_CENTER) / 127.0)

        # Claw toggle: fires only on the rising edge (press, not hold)
        claw_toggle = btn_x and not self._btn_x_prev
        self._btn_x_prev = btn_x

        return RobotCmds(
            drive_x     = drive_x,
            drive_y     = drive_y,
            drive_rot   = drive_rot,
            arm_pos1    = btn_a,
            arm_pos2    = btn_y,
            arm_home    = btn_back,
            claw_toggle = claw_toggle,
        )

    def close(self):
        """Stop the reader thread cleanly."""
        self._running = False

    # ── Background reader ─────────────────────────────────

    def _reader(self):
        """
        Runs in a daemon thread.
        inputs.get_gamepad() blocks until a single hardware event arrives,
        then returns immediately — no batching, no queue buildup.
        """
        while self._running:
            try:
                # Blocking call — wakes up the moment the OS delivers an event
                events = inputs.get_gamepad()
            except inputs.UnpluggedError:
                print("[Gamepad] Controller disconnected! Waiting to reconnect…")
                time.sleep(2)
                continue
            except Exception as e:
                print(f"[Gamepad] Reader error: {e}")
                time.sleep(0.1)
                continue

            for ev in events:
                if ev.ev_type == "Sync":
                    continue
                with self._lock:
                    self._apply_event(ev)

    def _apply_event(self, ev) -> None:
        """Update raw state from a single event (called inside the lock)."""
        match ev.code:
            case "ABS_X":      self._ax_left_x  = ev.state
            case "ABS_Y":      self._ax_left_y  = ev.state
            case "ABS_Z":      self._ax_right_z = ev.state    # Right stick horizontal
            case "BTN_THUMB2": self._btn_a      = bool(ev.state)  # A button (green)
            case "BTN_TOP":    self._btn_x      = bool(ev.state)  # X button (blue) — claw
            case "BTN_TRIGGER": self._btn_y     = bool(ev.state)  # Y button (yellow)
<<<<<<< HEAD
            case "BTN_THUMB": self._btn_back = bool(ev.state)
=======
            case "[BTN_BASE3]": self._btn_back = bool(ev.state)
>>>>>>> 95f233eebe463f1b78e7a5b8b62d824ec897052e

    # ── Helpers ───────────────────────────────────────────

    @staticmethod
    def _deadzone(value: float) -> float:
        """
        Zero out values within ±_DEADZONE, then rescale the remainder
        to the full -1.0…+1.0 range so there is no speed jump at the edge.
        """
        if abs(value) < _DEADZONE:
            return 0.0
        sign = 1.0 if value > 0 else -1.0
        return sign * (abs(value) - _DEADZONE) / (1.0 - _DEADZONE)

    @staticmethod
    def _find_gamepad(retries: int):
        for attempt in range(retries):
            pads = inputs.devices.gamepads
            if pads:
                print(f"[Gamepad] Connected: {pads[0]}")
                print("[Gamepad] 2.4G Wireless Twin USB joystick detected.")
                return pads[0]
            print(f"[Gamepad] No controller found. Retrying [{attempt + 1}/{retries}]…")
            time.sleep(1)
        raise RuntimeError(
            "2.4G Wireless Twin USB joystick not detected.\n"
            "  • Check USB wireless dongle connection\n"
            "  • Make sure dongle is powered on\n"
            "  • Run:  python3 -c \"import inputs; print(inputs.devices.gamepads)\""
        )