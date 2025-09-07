import os
import time
import smbus
import numpy as np
from imusensor.MPU9250 import MPU9250
import pickle
from utils.utils import norm,skew_symmetric_from_vector,predict_alpha ,quatFromAccMag
from scipy.linalg import expm
from pyquaternion import Quaternion
from ahrs.filters import Madgwick

## path of the current script
script_directory = os.path.dirname(os.path.abspath(__file__))
print("Script directory:", script_directory)

## data write
file = open(script_directory+'/data/quats.csv','w+')
file.write('w,x,y,z\n')

## MPU9250 SETUP
address = 0x68
bus = smbus.SMBus(1)
imu = MPU9250.MPU9250(bus, address)
imu.setSRD(1)
imu.begin()
np.set_printoptions(precision=4, suppress=True)


## quaternion publisher
import paho.mqtt.client as mqtt
import time

# MQTT Broker info
broker = 'localhost'  # Public broker for testing
port = 1883
topic = 'quaternion_madg'

client = mqtt.Client()
client.connect(broker, port, keepalive=60)






##filter params
sampling_rate =285


## filter variables
acc_prev = np.zeros(3) 
mag_prev = np.zeros(3)
gyr_bias = np.zeros(3)
delta = 1.0/sampling_rate


## bias and inizialization
n=2000

for i in range(n):
    
    start_time = time.perf_counter()
    imu.readSensor()
    acc_prev+=(imu.AccelVals/norm(imu.AccelVals))
    mag_prev+=(np.array([imu.MagVals[1],imu.MagVals[0],-imu.MagVals[2]])/norm(imu.MagVals))
    gyr_bias+=imu.GyroVals
    # while (time.perf_counter()-start_time)<delta: pass
    
    
acc_prev/=n
mag_prev/=n
gyr_bias/=n



total_sum=0
print("Start of filtering")

init_q = Quaternion().elements
client.publish('init_quaternion_madg',f'{init_q[0]},{init_q[1]},{init_q[2]},{init_q[3]}',retain=True)


madg_filter = Madgwick(frequency=sampling_rate)
q=init_q
while True:
    
    
    start_time = time.perf_counter()
    
    imu.readSensor()

    mag_correct = np.array([imu.MagVals[1],imu.MagVals[0],-imu.MagVals[2]])
        
    g = imu.GyroVals 
    a = imu.AccelVals
    m = mag_correct*1000
    
    # print(g,a,m)
    q = madg_filter.updateMARG(q,g,a,m)
    
    
    client.publish(topic, f'{q[0]},{q[1]},{q[2]},{q[3]}\n')
    
    while (time.perf_counter()-start_time)<delta: pass
    end_time = time.perf_counter()
    
    total_sum +=(end_time-start_time)*1e6
    
    
