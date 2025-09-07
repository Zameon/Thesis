import smbus
from imusensor.MPU9250 import MPU9250
import numpy as np
import time

address = 0x68
bus = smbus.SMBus(1)
imu = MPU9250.MPU9250(bus, address)
imu.setSRD(1)
imu.begin()
np.set_printoptions(precision=4, suppress=True)


print(imu.Magtransform)
print("Mag calib start in 5 seconds")

for i in range(5):
    print(i)
    time.sleep(1)
    
imu.caliberateMagPrecise()

print(imu.Magtransform)
print(imu.MagBias)