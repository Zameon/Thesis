import smbus2
import time
from pyquaternion import Quaternion
import numpy as np
from utils.utils import count_folders
import os

READING_MAX = 4096
SETPOINT = 0
AS5600_ADDR = 0x36       # Default I2C address
RAW_ANGLE_REG = 0x0C     # High byte of raw angle

# Open I2C bus 1 (SDA=GPIO2, SCL=GPIO3 on Raspberry Pi)
bus = smbus2.SMBus(1)

def read_raw_angle():
    # Read two bytes from RAW_ANGLE register
    high_byte = bus.read_byte_data(AS5600_ADDR, RAW_ANGLE_REG)
    low_byte = bus.read_byte_data(AS5600_ADDR, RAW_ANGLE_REG + 1)
    
    # Combine and mask to 12 bits
    raw_angle = ((high_byte << 8) | low_byte) & 0x0FFF
    raw_angle-=SETPOINT
    if raw_angle < 0 :
        raw_angle+=READING_MAX
    return raw_angle

def read_angle_degrees():
    raw = read_raw_angle()
    degrees = (raw * 360.0) / 4096.0
    return degrees

def set_setpoint():
    global SETPOINT
    SETPOINT = read_raw_angle()
    return
    
sampling_rate=285
quat = Quaternion()
delta = 1.0/sampling_rate

try:
    set_setpoint()
    
    i=count_folders("data/")
    run_folder = f"run{i}"

    angle_vel=0
    angle_acc=0

    prev_angle_vel=0
    prev_angle_acc=0
    prev_angle_deg=0

    f = open(f"data/{run_folder}/turntable.csv",mode="a+")
    f2 = open(f"data/{run_folder}/turntable_angular_measurements.csv",mode="a+")
    while True:
        
        start_time = time.perf_counter()
        angle_deg = read_angle_degrees()
        quat = Quaternion(axis=[0,0,1],angle = angle_deg * (np.pi/180))


        angle_vel = (angle_deg-prev_angle_deg)/delta
        angle_acc = (angle_vel - prev_angle_vel)/delta
        
        timestamp_ms = int(time.time() * 1000)
        elements = quat.elements
        line = f"{timestamp_ms}, {elements[0]}, {elements[1]}, {elements[2]}, {elements[3]}\n"
        line_angular = f"{timestamp_ms}, {angle_deg}, {angle_vel}, {angle_acc}\n"

        prev_angle_deg = angle_deg
        prev_angle_vel = angle_vel
        prev_angle_acc = angle_acc

        # Write to file (append mode)
        f.write(line)
        f2.write(line_angular)
        
        # print(line)
        while (time.perf_counter()-start_time)<delta: pass

except KeyboardInterrupt:
    print("Stopped by user")
    bus.close()
