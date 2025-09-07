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
topic_toggler = 'quaternion_toggler'
topic_madg = 'quaternion_madg'

client = mqtt.Client()
client.connect(broker, port, keepalive=60)




## Model loading
model_path_noise = "Thesis/Models/RF/RF_noise_9input_selected_data_2025_05_21_23_22.pkl"  # Replace with your actual file path
model_path_movement = "Thesis/Models/Tree/DecisionTree_9input_movement_2025_05_21_00_25.pkl"  # Replace with your actual file path

with open(model_path_noise, "rb") as f:
    model_noise = pickle.load(f)
with open(model_path_movement, "rb") as f:
    model_movement = pickle.load(f)

##filter params
sampling_rate =285
alpha = 0.001
dh=120
dl=60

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

init_q_toggler = quatFromAccMag(acc_prev,mag_prev)
init_q_madg= Quaternion().elements
client.publish('init_quaternion_toggler',f'{init_q_toggler[0]},{init_q_toggler[1]},{init_q_toggler[2]},{init_q_toggler[3]}',retain=True)
client.publish('init_quaternion_madg',f'{init_q_madg[0]},{init_q_madg[1]},{init_q_madg[2]},{init_q_madg[3]}',retain=True)


madg = Madgwick(frequency=sampling_rate)
q_madg=init_q_madg
while True:
    
    
    start_time = time.perf_counter()
    
    imu.readSensor()
    g = imu.GyroVals
    g_nobias = g-gyr_bias
    mag_correct = np.array([imu.MagVals[1],imu.MagVals[0],-imu.MagVals[2]])
    
    g_norm=norm(g)
    g_norm_nobias=norm(g_nobias)
    a_norm=norm(imu.AccelVals)
    m_norm=norm(mag_correct)  
    
    
    g_unit = imu.GyroVals/g_norm
    a_unit = imu.AccelVals/a_norm
    m_unit = mag_correct/m_norm
    g_unit_nobias=g_nobias/g_norm_nobias
    

    a = imu.AccelVals
    m = mag_correct*1000
    
    
    sample_input = [[*g_unit,*a_unit,*m_unit]]

    
    noise = model_noise.predict(sample_input)
    movement = model_movement.predict(sample_input)
    # movement = [False]
    
    a_noise=np.zeros(3)
    # m_noise=np.zeros(3)
    # a_noise=noise[0][0:3]
    m_noise=noise[0][3:6]
    
    omega = expm(skew_symmetric_from_vector(-g_nobias)*delta)
    
    acc_gyr = omega @ acc_prev
    mag_gyr = omega @ mag_prev
    
    cur_alpha = predict_alpha(i,movement[0],alpha,dh,dl)
    # print(noise,movement)
    
    gyr_acc_err_norm = norm(a_unit - acc_gyr)
    gyr_mag_err_norm = norm(m_unit - mag_gyr)

    model_acc_err_norm = norm(a_noise)
    model_mag_err_norm = norm(m_noise)
    
    # Avoid division by zero with small epsilon
    eps = 1e-8
    gyr_acc_alpha = (cur_alpha * gyr_acc_err_norm) / (model_acc_err_norm + gyr_acc_err_norm + eps)
    gyr_mag_alpha = (cur_alpha * gyr_mag_err_norm) / (model_mag_err_norm + gyr_mag_err_norm + eps)

    model_acc_alpha = model_acc_err_norm / (model_acc_err_norm + gyr_acc_err_norm + eps)
    model_mag_alpha = model_mag_err_norm / (model_mag_err_norm + gyr_mag_err_norm + eps)

    acc_vec = acc_gyr + gyr_acc_alpha * (a_unit - model_acc_alpha * a_noise - acc_gyr)
    mag_vec = mag_gyr + gyr_mag_alpha * (m_unit - model_mag_alpha * m_noise - mag_gyr)

    # acc_vec = acc_gyr + cur_alpha * (a_unit - acc_gyr)
    # mag_vec = mag_gyr + cur_alpha * (m_unit - mag_gyr)

    acc_prev = acc_vec /norm(acc_vec)
    mag_prev = mag_vec /norm(mag_vec)
    
    
    q_madg = madg.updateMARG(q_madg,g,a,m)

    q_toggler = quatFromAccMag(acc_prev,mag_prev)
    
    client.publish(topic_toggler, f'{q_toggler[0]},{q_toggler[1]},{q_toggler[2]},{q_toggler[3]}\n')
    client.publish(topic_madg, f'{q_madg[0]},{q_madg[1]},{q_madg[2]},{q_madg[3]}\n')
    
    while (time.perf_counter()-start_time)<delta: pass
    end_time = time.perf_counter()
    
    total_sum +=(end_time-start_time)*1e6
    
    
