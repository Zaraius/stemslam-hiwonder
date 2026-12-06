# StemSlam Hiwonder Robot

## Controls

- Left stick: move the robot forward, backward, and side to side.
- Right stick: rotate the robot.
- Y: move the arm to the carry pose.
- A: move the arm to the pick-up pose.
- B: move the arm to the home position.
- X: toggle the claw open or closed.

## Demo video

<video controls src="StemSlamHiwonderDemo.MOV" title="DemoVideo"></video>
You can also view link here if it doesn't load: [Google Drive Link](https://drive.google.com/file/d/1w0gYJFG8y9FEVot6MvvHJof7n2XCqCKM/view?usp=sharing)

This robot is set up to start automatically when the Raspberry Pi turns on, as long as the controller is connected over Bluetooth and switched on. The controller also needs to be recognized by the Pi. The current controller setup notes describe a wireless USB receiver, so check that the connection method matches the controller you are using.

## Connecting to the Raspberry Pi

You can connect to either robot with SSH:

```text
ssh pi@192.168.16.72
ssh pi@192.168.16.50
```

The password is `StemSlam`. These IP addresses can change, so they may not always work.

## What the files do

- `start_robot.sh` runs when the Pi starts. It opens the project's virtual environment and starts `robot_teleop.py`.
- `robot_teleop.py` brings the controller and robot together. Change the Home, Position 1 (pick-up), and Position 2 (carry) poses here. This is also where you can adjust the arm movement time and driving speed.
- `gamepad_control.py` reads the controller's sticks and buttons. Change this file to adjust button assignments or support a different controller.
- `unified_robot.py` provides shared robot-control functions used by the teleoperation program.
- `board_controller.py` works closer to the hardware, communicating with the robot's control board.
- `test_controller.py` and `test_controller_guided.py` are optional tools for checking a controller's buttons and sticks. They are not needed for normal use, but can help when setting up a different controller or troubleshooting input.

## Running it manually

From the project folder, activate the virtual environment and start the teleoperation program:

```bash
source venv/bin/activate
python3 robot_teleop.py
```

Press `Ctrl+C` to stop it. The startup script expects the project to be at `/home/pi/stemslam-hiwonder` and the virtual environment to be in its `venv` folder.

## Changing movement

In `robot_teleop.py`, edit the pose values under `ARM_HOME`, `ARM_POSITION_1`, and `ARM_POSITION_2`. Make small adjustments and check that each position is safe before using it. Increase `ARM_DURATION` to make arm movements slower, or lower `DRIVE_GAIN` to reduce the robot's driving speed.
