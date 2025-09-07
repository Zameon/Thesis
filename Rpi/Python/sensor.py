import os
import sys
import time
import smbus
import numpy as np
import os
from imusensor.MPU9250 import MPU9250
import pickle
from utils.utils import norm



script_directory = os.path.dirname(os.path.abspath(__file__))
print("Script directory:", script_directory)

address = 0x68
bus = smbus.SMBus(1)
imu = MPU9250.MPU9250(bus, address)
imu.setSRD(1)
imu.begin()
np.set_printoptions(precision=4, suppress=True)



file = open(script_directory+'/data/magnetometer.csv','w+')
file.write('mag_x,mag_y,mag_z,acc_x,acc_y,acc_z,gyr_x,gyr_y,gyr_z\n')

model_path = "Thesis/Models/RF/RF_noise_9input_selected_data_2025_05_21_23_22.pkl"  # Replace with your actual file path
model_path_tree = "Thesis/Models/Tree/DecisionTree_9input_movement_2025_05_21_00_25.pkl"  # Replace with your actual file path
with open(model_path, "rb") as f:
    model = pickle.load(f)

with open(model_path_tree, "rb") as f:
    model_tree = pickle.load(f)

total_sum=0
n=1000 
for _ in range(n):
    sample_input = np.random.rand(1,9)

    start_time = time.perf_counter()
    imu.readSensor()
    _ = model.predict(sample_input)
    _ = model_tree.predict(sample_input)
    
    # while (time.perf_counter() - start_time) < 1e-2: pass
    norm_mag = norm(imu.MagVals)
    magvec = imu.MagVals / norm_mag

    gyrvec = imu.GyroVals 

    norm_acc = norm(imu.AccelVals)
    accvec = imu.AccelVals / norm_acc
    
    end_time = time.perf_counter()

    # print(imu.RawMagVals / np.linalg.norm(imu.RawMagVals))
    file.write(f'{magvec[0]},{magvec[1]},{magvec[2]},{accvec[0]},{accvec[1]},{accvec[2]},{gyrvec[0]},{gyrvec[1]},{gyrvec[2]}\n')
    # Convert seconds to microseconds
    # time.sleep(0.1)
    inference_time_us = (end_time - start_time) * 1e6
    total_sum+=inference_time_us

print(f"Inference time: {total_sum/n:.4f} microseconds. Total time: {total_sum/1e6}")