import numpy as np
import os

def count_folders(path,increment=False):
    """
    Reads a number from a text file, erases it,
    writes the incremented value, and returns the original number.
    """
    
    file_path = path+"runid.txt"

    # Read current number
    with open(file_path, 'r') as file:
        content = file.read().strip()
        current_value = int(content) if content else 0

    # Increment value
    if increment:
        new_value = current_value + 1

        # Overwrite file with new value
        with open(file_path, 'w') as file:
            file.write(str(new_value))
        return new_value

    return current_value
    

def norm(v):
    """Compute the Euclidean norm (magnitude) of a 3D vector."""
    normval = (v[0]**2 + v[1]**2 + v[2]**2) ** 0.5
    return normval

def skew_symmetric_from_vector(v):
    return np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])


def square_wave(i,dh,dl):
        period =dh + dl
        return 1 if (i % period) < dh else 0

def predict_alpha(index,movement,alpha,dh,dl):  
        if movement == True:
            return alpha * square_wave(index,dh,dl)
        else:
            return alpha
        
def quatFromRotMat(R):
    """Gets a quaternion from a rotation matrix."""
    assert R.shape == (3, 3)

    w_sq = (1 + R[0, 0] + R[1, 1] + R[2, 2]) / 4
    x_sq = (1 + R[0, 0] - R[1, 1] - R[2, 2]) / 4
    y_sq = (1 - R[0, 0] + R[1, 1] - R[2, 2]) / 4
    z_sq = (1 - R[0, 0] - R[1, 1] + R[2, 2]) / 4

    q = np.zeros((4,), float)
    q[0] = np.sqrt(w_sq)
    q[1] = np.copysign(np.sqrt(x_sq), R[2, 1] - R[1, 2])
    q[2] = np.copysign(np.sqrt(y_sq), R[0, 2] - R[2, 0])
    q[3] = np.copysign(np.sqrt(z_sq), R[1, 0] - R[0, 1])
    return q


def quatFromAccMag(acc, mag):
    """Calculates an initial orientation from a accelerometer and magnetomter sample."""
    assert acc.shape == (3,)
    assert mag.shape == (3,)
    z = acc
    x = np.cross(np.cross(z, -mag), z)
    y = np.cross(z, x)
    R = np.column_stack([x/np.linalg.norm(x), y/np.linalg.norm(y), z/np.linalg.norm(z)])
    return quatFromRotMat(R)


import math

def detect_motion(ax, ay, az, gx, gy, gz, mx, my, mz):
    """
    Return True if the IMU is moving (non-stationary), False if stationary.
    Thresholds on total accel and gyro magnitude are used.
    """
    # Total acceleration magnitude (m/s^2) and gyro magnitude (rad/s)
    a_mag = math.sqrt(ax*ax + ay*ay + az*az)
    w_mag = math.sqrt(gx*gx + gy*gy + gz*gz)
    # Define thresholds (example values; tune for your IMU):
    g = 9.81           # gravity (m/s^2)
    a_thresh = 0.5     # allowed accel deviation (m/s^2)
    w_thresh = 0.1     # gyro threshold (rad/s)
    # Movement detected if acceleration is far from g or gyro rate is above threshold:
    if abs(a_mag - g) > a_thresh or w_mag > w_thresh:
        return [True]   # moving
    else:
        return [False]  # stationary
