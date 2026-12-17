#!/bin/sh
# APPLaunch entry point. The log is ~/frametap/logs/frametap.log.
# For development, uncomment these:
#   FRAMETAP_DEBUG=1: per-second stats and every BLE frame in the log
#   FAKETAP_IMU_LOG: raw IMU samples of the last run, for replaying the gyro filter on a PC (tools/imu_replay.py)
# export FRAMETAP_DEBUG=1
# export FAKETAP_IMU_LOG=/home/pi/frametap/logs/imu-last.bin
exec /usr/bin/python3 /home/pi/frametap/app/frametap.py
