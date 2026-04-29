#!/usr/bin/env python3
"""
test_controller.py
------------------
Interactive controller button mapper for wireless Twin USB joystick.

Instructions:
  1. Connect your 2.4G wireless Twin USB joystick
  2. Run: python3 test_controller.py
  3. Press buttons and move sticks, watch which events fire
  4. Record the button/axis names (e.g., BTN_SOUTH, ABS_X, etc.)
  5. Use this info to update gamepad_control.py

Example output when pressing the A button:
  [EVENT] code: BTN_SOUTH  state: 1   (pressed)
  [EVENT] code: BTN_SOUTH  state: 0   (released)
"""

import inputs
import time
from collections import defaultdict

def main():
    print("=" * 70)
    print("  CONTROLLER BUTTON MAPPER")
    print("=" * 70)
    
    # Find available gamepads
    pads = inputs.devices.gamepads
    if not pads:
        print("[ERROR] No gamepad detected. Check USB connection.")
        return
    
    print(f"\n[INFO] Found gamepad: {pads[0]}")
    print("\n" + "=" * 70)
    print("  PRESS BUTTONS & MOVE STICKS — Press Ctrl-C to exit")
    print("=" * 70)
    print()
    
    # Track all events seen
    events_log = defaultdict(list)
    start_time = time.time()
    
    try:
        while True:
            try:
                events = inputs.get_gamepad()
            except inputs.UnpluggedError:
                print("[ERROR] Controller disconnected!")
                return
            
            for ev in events:
                if ev.ev_type == "Sync":
                    continue
                
                elapsed = time.time() - start_time
                
                # Format event info
                code = ev.code
                state = ev.state
                
                # Pretty print
                if code.startswith("ABS_"):
                    # Analog stick/trigger (0 to 65535)
                    normalized = state / 32767.0  # center is 0
                    print(f"[{elapsed:7.2f}s] {code:12s}  state: {state:6d}  (normalized: {normalized:+.3f})")
                else:
                    # Button (0 or 1)
                    action = "pressed" if state else "released"
                    print(f"[{elapsed:7.2f}s] {code:12s}  state: {state}     ({action})")
                
                # Log for summary at the end
                events_log[code].append((state, elapsed))
    
    except KeyboardInterrupt:
        print("\n\n" + "=" * 70)
        print("  SUMMARY — Buttons/Axes seen:")
        print("=" * 70)
        for code in sorted(events_log.keys()):
            first_state = events_log[code][0][0]
            first_time = events_log[code][0][1]
            print(f"  {code:15s}  (first seen at {first_time:.2f}s)")
        print("=" * 70)


if __name__ == "__main__":
    main()
