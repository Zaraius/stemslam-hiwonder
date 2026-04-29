#!/bin/bash
# Robot startup script
cd /home/pi/stemslam-hiwonder/
source venv/bin/activate
python robot_teleop.py
