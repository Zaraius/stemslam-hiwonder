#!/usr/bin/env python3
"""
test_controller_guided.py
-------------------------
Interactive guided test for button mapping.
Asks you to press each button in sequence and records the events.

This will help us build the exact button mapping for your wireless controller.
"""

import inputs
import time
import sys
from collections import defaultdict

class ControllerTestGuide:
    def __init__(self):
        self.mappings = {}
        self.all_events = defaultdict(list)
        
    def test_button(self, label, description, timeout=5):
        """
        Waits for a button press, records it.
        """
        print(f"\n{'─' * 70}")
        print(f"  TEST: {label}")
        print(f"  {description}")
        print(f"  ⏱  Waiting {timeout}s… Press the button now!")
        print(f"{'─' * 70}")
        
        event_codes = set()
        start = time.time()
        
        try:
            while time.time() - start < timeout:
                try:
                    events = inputs.get_gamepad()
                except inputs.UnpluggedError:
                    print("[ERROR] Controller disconnected!")
                    return None
                
                for ev in events:
                    if ev.ev_type == "Sync":
                        continue
                    
                    self.all_events[ev.code].append(ev.state)
                    
                    # On button press (state=1 for buttons, state±max for axes)
                    if (ev.code.startswith("BTN_") and ev.state == 1) or \
                       (ev.code.startswith("ABS_") and abs(ev.state) > 10000):
                        event_codes.add(ev.code)
                        print(f"    ✓ Detected: {ev.code}  (state: {ev.state})")
        
        except KeyboardInterrupt:
            pass
        
        if event_codes:
            # Take the first event seen (should be the main button)
            code = sorted(event_codes)[0]
            self.mappings[label] = code
            print(f"  → Mapped to: {code}")
            return code
        else:
            print(f"  ✗ No button detected. Try again in the next test.")
            return None
    
    def run(self):
        print("=" * 70)
        print("  GUIDED CONTROLLER BUTTON MAPPER")
        print("  2.4G Wireless Twin USB Joystick")
        print("=" * 70)
        
        pads = inputs.devices.gamepads
        if not pads:
            print("[ERROR] No gamepad detected!")
            print("  • Check USB connection")
            print("  • Make sure the wireless dongle is plugged in")
            print("  • Run: python3 -c \"import inputs; print(inputs.devices.gamepads)\"")
            return
        
        print(f"\n[OK] Found gamepad: {pads[0]}\n")
        
        # Test each button/axis
        self.test_button(
            "LEFT_STICK_VERTICAL",
            "Push left stick UP",
            timeout=4
        )
        
        self.test_button(
            "LEFT_STICK_HORIZONTAL",
            "Push left stick RIGHT",
            timeout=4
        )
        
        self.test_button(
            "RIGHT_STICK_HORIZONTAL",
            "Push right stick RIGHT",
            timeout=4
        )
        
        self.test_button(
            "BUTTON_A",
            "Press green A button (arm position 1)",
            timeout=4
        )
        
        self.test_button(
            "BUTTON_Y",
            "Press yellow Y button (arm position 2)",
            timeout=4
        )
        
        self.test_button(
            "BUTTON_X",
            "Press blue X button (claw toggle)",
            timeout=4
        )
        
        self.test_button(
            "BUTTON_BACK",
            "Press Back/Select button (arm home)",
            timeout=4
        )
        
        # Summary
        print("\n" + "=" * 70)
        print("  MAPPING SUMMARY")
        print("=" * 70)
        print()
        for label, code in sorted(self.mappings.items()):
            print(f"  {label:30s} → {code}")
        print()
        print("=" * 70)
        print("  NEXT STEPS:")
        print("  1. Copy the mappings above")
        print("  2. Share them with the developer")
        print("  3. They'll update gamepad_control.py with these codes")
        print("=" * 70)


if __name__ == "__main__":
    try:
        guide = ControllerTestGuide()
        guide.run()
    except KeyboardInterrupt:
        print("\n\n[INFO] Test cancelled.")
        sys.exit(0)
