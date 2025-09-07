import numpy as np
from utils.utils import count_folders
from pyquaternion import Quaternion


a = Quaternion([ 0.0041, -0.7427,  0.6696, -0.0085])
b = Quaternion([ 0.0042, -0.7322,  0.681 , -0.0085])


print(a.inverse * b)

