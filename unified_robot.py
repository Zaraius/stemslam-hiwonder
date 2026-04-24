#!/usr/bin/env python3
import sys
import time
import os
import struct
import threading
import queue
import serial

try:
    import smbus2
except ImportError:
    print("[WARNING] smbus2 not installed. Drivetrain will not function. Run: pip3 install smbus2")

# =========================================================================
# CONSTANTS & UTILS
# =========================================================================

# --- I2C Motor Constants ---
I2C_BUS = 1
MOTOR_ADDR = 0x34
REG_MOTOR_TYPE = 20
REG_POLARITY = 21
REG_SPEED = 51
MOTOR_TYPE_JGB37_520_12V_110RPM = 3

# --- V5 CRC8 Table ---
crc8_table = [
    0, 94, 188, 226, 97, 63, 221, 131, 194, 156, 126, 32, 163, 253, 31, 65, 157, 195, 33, 127, 252, 162, 64, 30, 95, 1, 227, 189, 62, 96, 130, 220, 35, 125, 159, 193, 66, 28, 254, 160, 225, 191, 93, 3, 128, 222, 60, 98, 190, 224, 2, 92, 223, 129, 99, 61, 124, 34, 192, 158, 29, 67, 161, 255, 70, 24, 250, 164, 39, 121, 155, 197, 132, 218, 56, 102, 229, 187, 89, 7, 219, 133, 103, 57, 186, 228, 6, 88, 25, 71, 165, 251, 120, 38, 196, 154, 101, 59, 217, 135, 4, 90, 184, 230, 167, 249, 27, 69, 198, 152, 122, 36, 248, 166, 68, 26, 153, 199, 37, 123, 58, 100, 134, 216, 91, 5, 231, 185, 140, 210, 48, 110, 237, 179, 81, 15, 78, 16, 242, 172, 47, 113, 147, 205, 17, 79, 173, 243, 112, 46, 204, 146, 211, 141, 111, 49, 178, 236, 14, 80, 175, 241, 19, 77, 206, 144, 114, 44, 109, 51, 209, 143, 12, 82, 176, 238, 50, 108, 142, 208, 83, 13, 239, 177, 240, 174, 76, 18, 145, 207, 45, 115, 202, 148, 118, 40, 171, 245, 23, 73, 8, 86, 180, 234, 105, 55, 213, 139, 87, 9, 235, 181, 54, 104, 138, 212, 149, 203, 41, 119, 244, 170, 72, 22, 233, 183, 85, 11, 136, 214, 52, 106, 43, 117, 151, 201, 74, 20, 246, 168, 116, 42, 200, 150, 21, 75, 169, 247, 182, 232, 10, 84, 215, 137, 107, 53
]

def checksum_crc8(data):
    check = 0
    for b in data: check = crc8_table[check ^ b]
    return check & 0x00FF

# =========================================================================
# CLASS 1: V5 ARM CONTROLLER (Serial)
# =========================================================================
class V5Controller:
    """Handles the 6-DOF arm on the V5 STM32 Board via /dev/rrc"""
    def __init__(self):
        self.serial = serial.Serial("/dev/rrc", 1000000, timeout=0.5)
        self.serial.rts = False
        self.serial.dtr = False
        self.v5_queue = queue.Queue(maxsize=1)
        self.v5_lock = threading.Lock()
        self.v5_running = True
        threading.Thread(target=self._v5_recv_task, daemon=True).start()

    def _v5_recv_task(self):
        state = 0
        frame = []
        recv_count = 0
        data_len = 0
        while self.v5_running:
            try:
                raw = self.serial.read()
                if not raw: continue
                for byte in raw:
                    if state == 0:
                        if byte == 0xAA: state = 1
                    elif state == 1:
                        if byte == 0x55: state = 2
                        else: state = 0
                    elif state == 2:
                        frame = [byte]
                        state = 3
                    elif state == 3:
                        data_len = byte
                        frame.append(byte)
                        recv_count = 0
                        if data_len == 0: state = 5
                        else: state = 4
                    elif state == 4:
                        frame.append(byte)
                        recv_count += 1
                        if recv_count >= data_len: state = 5
                    elif state == 5:
                        if checksum_crc8(bytes(frame)) == byte:
                            if frame[0] == 5: # 5 = Bus Servo Function
                                try: self.v5_queue.put_nowait(bytes(frame[2:]))
                                except queue.Full: pass
                        state = 0
            except Exception: pass

    def _v5_write(self, func, data):
        buf = [0xAA, 0x55, int(func)]
        buf.append(len(data))
        buf.extend(data)
        buf.append(checksum_crc8(bytes(buf[2:])))
        with self.v5_lock:
            self.serial.write(bytes(buf))

    def move(self, servo_id, position, duration):
        data = [0x01, duration & 0xFF, (duration >> 8) & 0xFF, 1]
        data.extend(struct.pack("<BH", servo_id, position))
        self._v5_write(5, data)

    def get_position(self, servo_id):
        while not self.v5_queue.empty(): self.v5_queue.get()
        self._v5_write(5, [0x05, servo_id])
        try:
            data = self.v5_queue.get(timeout=0.2)
            sid, cmd, success, pos = struct.unpack("<BBbh", data)
            if success == 0: return pos
        except queue.Empty: return None

    def enable_torque(self, servo_id):
        self._v5_write(5, [0x0B, servo_id])

    def close(self):
        self.v5_running = False
        self.serial.close()

# =========================================================================
# CLASS 2: V3 ARM CONTROLLER (Serial)
# =========================================================================
class DirectSerialController:
    """Handles the 6-DOF arm on older V3 boards via /dev/ttyS0"""
    
    MOVE_TIME_WRITE = 1
    MOVE_STOP = 12
    POS_READ = 28
    LOAD_UNLOAD_WRITE = 31
    
    def __init__(self, port="/dev/ttyS0", baudrate=115200, rx_pin=4, tx_pin=27, poll_rate=0.02):
        try: import RPi.GPIO as GPIO
        except ImportError: pass
        
        self.ser = serial.Serial(port, baudrate, timeout=0.1)
        self.rx_pin = rx_pin
        self.tx_pin = tx_pin
        
        GPIO.setmode(GPIO.BCM)
        GPIO.setwarnings(False)
        GPIO.setup(self.rx_pin, GPIO.OUT)
        GPIO.setup(self.tx_pin, GPIO.OUT)
        self._set_write_mode()
        
        self.positions = {}
        self.position_lock = threading.Lock()
        self.servos_to_poll = set()
        self.servo_list_lock = threading.Lock()
        
        self.poll_rate = poll_rate
        self.running = True
        self.poll_thread = threading.Thread(target=self._poll_positions, daemon=True)
        self.poll_thread.start()
        time.sleep(0.1)
    
    def _set_write_mode(self):
        import RPi.GPIO as GPIO
        GPIO.output(self.tx_pin, GPIO.HIGH)
        GPIO.output(self.rx_pin, GPIO.LOW)
    
    def _set_read_mode(self):
        import RPi.GPIO as GPIO
        GPIO.output(self.rx_pin, GPIO.HIGH)
        GPIO.output(self.tx_pin, GPIO.LOW)
    
    def _checksum(self, data):
        return (~sum(data) & 0xFF)
    
    def _send_command(self, servo_id, cmd, params=None):
        self._set_write_mode()
        packet = bytearray([0x55, 0x55, servo_id])
        if params is None: params = []
        
        packet.append(3 + len(params))
        packet.append(cmd)
        packet.extend(params)
        packet.append(self._checksum(packet[2:]))
        self.ser.write(packet)
    
    def _read_position_once(self, servo_id):
        try:
            self._set_write_mode()
            packet = bytearray([0x55, 0x55, servo_id, 3, self.POS_READ])
            packet.append(self._checksum(packet[2:]))
            self.ser.write(packet)
            
            self.ser.reset_input_buffer()
            time.sleep(0.00034)
            self._set_read_mode()
            self.ser.reset_input_buffer()
            time.sleep(0.005)
            
            if self.ser.in_waiting > 0:
                data = self.ser.read(self.ser.in_waiting)
                if len(data) >= 7 and data[0] == 0x55 and data[1] == 0x55 and data[4] == self.POS_READ:
                    pos = struct.unpack('<h', data[5:7])[0]
                    with self.position_lock:
                        self.positions[servo_id] = pos
                    return pos
        except Exception: pass
        return None
    
    def _poll_positions(self):
        while self.running:
            with self.servo_list_lock:
                servos = list(self.servos_to_poll)
            for servo_id in servos:
                if not self.running: break
                self._read_position_once(servo_id)
            time.sleep(self.poll_rate)
    
    def register_servo(self, servo_id):
        with self.servo_list_lock: self.servos_to_poll.add(servo_id)
    
    def move(self, servo_id, position, duration=250):
        position = max(0, min(1000, position))
        duration = max(0, min(30000, duration))
        params = list(struct.pack('<HH', position, duration))
        self._send_command(servo_id, self.MOVE_TIME_WRITE, params)
    
    def get_position(self, servo_id):
        with self.position_lock:
            return self.positions.get(servo_id, None)
    
    def enable_torque(self, servo_id):
        self._send_command(servo_id, self.LOAD_UNLOAD_WRITE, [1])

    def close(self):
        self.running = False
        if self.poll_thread.is_alive():
            self.poll_thread.join(timeout=1.0)
        self.ser.close()
        import RPi.GPIO as GPIO
        GPIO.cleanup()


# =========================================================================
# CLASS 3: UNIFIED ROBOT WRAPPER
# =========================================================================
class UnifiedRobot:
    """
    Master controller. Detects the arm serial board (V3 or V5) and establishes
    a dedicated I2C bridge for the drivetrain.
    """
    def __init__(self):
        # 1. Initialize Arm Controller
        if os.path.exists("/dev/rrc"):
            print("[INFO] Arm Controller: Detected V5 Board (/dev/rrc)")
            self.arm_controller = V5Controller()
            self.arm_type = "V5"
        else:
            print("[INFO] Arm Controller: Detected V3 Board (/dev/ttyS0)")
            self.arm_controller = DirectSerialController()
            self.arm_type = "V3"
            
        # 2. Initialize Drivetrain Controller (I2C)
        self.motor_speeds = [0, 0, 0, 0]
        self.i2c_bus = None
        try:
            self.i2c_bus = smbus2.SMBus(I2C_BUS)
            # Wake up and configure the motor driver
            self.i2c_bus.write_byte_data(MOTOR_ADDR, REG_MOTOR_TYPE, MOTOR_TYPE_JGB37_520_12V_110RPM)
            time.sleep(0.1)
            self.i2c_bus.write_byte_data(MOTOR_ADDR, REG_POLARITY, 0)
            time.sleep(0.1)
            print(f"[INFO] Drivetrain: Initialized I2C Hat at address 0x{MOTOR_ADDR:02X}")
        except Exception as e:
            print(f"[ERROR] Drivetrain I2C initialization failed: {e}")

    # --- ARM METHODS ---
    def set_servo(self, servo_id, position, duration=500):
        """Move a joint on the arm (0-1000 position limit)"""
        if self.arm_type == "V3":
            self.arm_controller.register_servo(servo_id)
        self.arm_controller.move(servo_id, int(position), int(duration))

    def get_servo(self, servo_id):
        """Read a joint on the arm"""
        if self.arm_type == "V3":
            self.arm_controller.register_servo(servo_id)
        return self.arm_controller.get_position(servo_id)

    def enable_torque(self, servo_id):
        self.arm_controller.enable_torque(servo_id)

    # --- DRIVETRAIN METHODS ---
    def set_motor(self, motor_id, speed):
        """Set an individual wheel speed (-100 to 100) via I2C"""
        if not self.i2c_bus: return
        
        speed = max(-100, min(100, int(speed)))
        if 1 <= motor_id <= 4:
            self.motor_speeds[motor_id - 1] = speed
            
        speed_bytes = [s & 0xFF for s in self.motor_speeds]
        try:
            self.i2c_bus.write_i2c_block_data(MOTOR_ADDR, REG_SPEED, speed_bytes)
        except Exception as e:
            print(f"[WARNING] I2C Write failed: {e}")

    def set_drivetrain(self, m1, m2, m3, m4):
        """Set all 4 wheels simultaneously (-100 to 100)"""
        if not self.i2c_bus: return
        
        self.motor_speeds = [
            max(-100, min(100, int(m1))),
            max(-100, min(100, int(m2))),
            max(-100, min(100, int(m3))),
            max(-100, min(100, int(m4)))
        ]
        
        speed_bytes = [s & 0xFF for s in self.motor_speeds]
        try:
            self.i2c_bus.write_i2c_block_data(MOTOR_ADDR, REG_SPEED, speed_bytes)
        except Exception as e:
            print(f"[WARNING] I2C Write failed: {e}")

    # --- SHUTDOWN ---
    def close(self):
        print("[INFO] Shutting down robot...")
        self.set_drivetrain(0, 0, 0, 0) # Kill motors
        time.sleep(0.1)
        if self.i2c_bus:
            self.i2c_bus.close()
        self.arm_controller.close()


# =========================================================================
# SYSTEM TEST
# =========================================================================
if __name__ == "__main__":
    bot = UnifiedRobot()
    print("\n--- RUNNING SYSTEM TEST ---")
    
    # 1. Test Drivetrain
    print("Testing Chassis: Driving forward at 40%...")
    bot.set_drivetrain(40, 40, 40, 40)
    time.sleep(1.5)
    
    print("Testing Chassis: Stopping...")
    bot.set_drivetrain(0, 0, 0, 0)
    time.sleep(1)

    # 2. Test Arm
    test_joint = 3
    print(f"Testing Arm: Waking up Joint {test_joint}...")
    bot.enable_torque(test_joint)
    time.sleep(0.1)
    
    print(f"Testing Arm: Moving Joint {test_joint} to 500...")
    bot.set_servo(test_joint, 250, duration=1000)
    time.sleep(1.5)
    
    pos = bot.get_servo(test_joint)
    print(f"Result: Joint {test_joint} arrived at position {pos}")
    
    # Cleanup
    bot.close()
    print("--- TEST COMPLETE ---")