#!/usr/bin/env python3
"""
gamepad_control.py
------------------
Logitech F310 controller input handler — threaded, lag-free.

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
  • Flip the switch on the BACK of the F310 to 'X' (XInput mode).
  • Verify detection: python3 -c "import inputs; print(inputs.devices.gamepads)"

Button layout
-------------
  Left  stick  ↑↓   Forward / Back   (always active)
  Left  stick  ←→   Strafe           (always active)
  Right stick  ←→   Spin / Rotate    (always active)
  A  (green)        Arm → Position 1
  Y  (yellow)       Arm → Position 2
  X  (blue)         Toggle claw open / closed  (edge-detected)
  Back              Arm → Home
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
#  F310 XInput axis / button codes
# ─────────────────────────────────────────────

_AXIS_RANGE = 32767
_DEADZONE   = 0.08   # normalised — tune up if your stick drifts at rest


# ─────────────────────────────────────────────
#  Controller class
# ─────────────────────────────────────────────

class GamepadControl:
    """
    Reads a Logitech F310 (XInput mode) in a background thread.
    Call get_cmds() from your main loop — always returns the current state
    with zero event-queue lag.
    """

    def __init__(self, retries: int = 10):
        self._gamepad = self._find_gamepad(retries)

        # ── Raw hardware state (written by reader thread) ──
        self._lock = threading.Lock()

        self._ax_left_x:  int = 0    # ABS_X
        self._ax_left_y:  int = 0    # ABS_Y
        self._ax_right_x: int = 0    # ABS_RX

        self._btn_a:    bool = False  # BTN_SOUTH
        self._btn_x:    bool = False  # BTN_WEST  — claw
        self._btn_y:    bool = False  # BTN_NORTH
        self._btn_back: bool = False  # BTN_SELECT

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
            ax_rx    = self._ax_right_x
            btn_a    = self._btn_a
            btn_x    = self._btn_x
            btn_y    = self._btn_y
            btn_back = self._btn_back

        # Normalise axes and apply deadzone
        drive_x   = self._deadzone(-ax_ly / _AXIS_RANGE)   # invert Y: push up = positive
        drive_y   = self._deadzone( ax_lx / _AXIS_RANGE)
        drive_rot = self._deadzone( ax_rx / _AXIS_RANGE)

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
            case "ABS_RX":     self._ax_right_x = ev.state
            case "BTN_SOUTH":  self._btn_a    = bool(ev.state)
            case "BTN_NORTH":   self._btn_x    = bool(ev.state)
            case "BTN_WEST":  self._btn_y    = bool(ev.state)
            case "BTN_SELECT": self._btn_back = bool(ev.state)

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
                print("[Gamepad] Make sure the F310 back switch is set to 'X' (XInput mode).")
                return pads[0]
            print(f"[Gamepad] No controller found. Retrying [{attempt + 1}/{retries}]…")
            time.sleep(1)
        raise RuntimeError(
            "Logitech F310 not detected.\n"
            "  • Check USB connection\n"
            "  • Flip the back switch to 'X' (XInput mode)\n"
            "  • Run:  python3 -c \"import inputs; print(inputs.devices.gamepads)\""
        )