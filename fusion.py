import serial
import numpy as np
from madgwick import MadgwickAHRS
from quaternion import Quaternion
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster
from collections import deque
import statistics

# --- Config ---
PORT = '/dev/ttyUSB0'        
BAUD = 115200
SAMPLE_PERIOD = 0.01  
BETA = 0.5

# --- Init ---
ser = serial.Serial(PORT, BAUD, timeout=0.02)
ahrs = MadgwickAHRS(sampleperiod=SAMPLE_PERIOD, beta=BETA)

WINDOW = 7   # median window
alpha = 0.15  # light smooth after median

# -------- Low pass filter parameter --------
lp_alpha = 0.2

# -------- LP previous values --------
accel_lp = np.zeros(3)

gyro_lp  = np.zeros(3)
mag_lp   = np.zeros(3)

accel_buf = [deque(maxlen=WINDOW) for _ in range(3)]
gyro_buf  = [deque(maxlen=WINDOW) for _ in range(3)]
mag_buf   = [deque(maxlen=WINDOW) for _ in range(3)]

accel_f = np.zeros(3)
gyro_f  = np.zeros(3)
mag_f   = np.zeros(3)

# --- ROS2 Init ---
rclpy.init()

node = Node("imu_quaternion_publisher")
publisher = node.create_publisher(Imu, "/imu_data", 10)

imu_msg = Imu()
tf_broadcaster = TransformBroadcaster(node)

while True:
    line = ser.readline().decode('utf-8', errors='ignore').strip()

    # Skip non-data lines (like calibration messages)
    if ',' not in line:
        print("MSG:", line)
        continue

    parts = line.split(',')
    if len(parts) != 9:
        continue

    try:
        ax, ay, az = float(parts[0]), float(parts[1]), float(parts[2])
        gx, gy, gz = float(parts[3]), float(parts[4]), float(parts[5])
        mx, my, mz = float(parts[6]), float(parts[7]), float(parts[8])
    except ValueError:
        continue

    # --- Stage 1: Median filter ---
    for i, v in enumerate([ax, ay, az]):
        accel_buf[i].append(v)
    for i, v in enumerate([gx, gy, gz]):
        gyro_buf[i].append(v * (np.pi / 180.0))
    for i, v in enumerate([mx, my, mz]):
        mag_buf[i].append(v)

    accel_med = np.array([statistics.median(accel_buf[i]) for i in range(3)])
    gyro_med  = np.array([statistics.median(gyro_buf[i]) for i in range(3)])
    mag_med   = np.array([statistics.median(mag_buf[i]) for i in range(3)])

    # --- Stage 2: Light exponential smooth on top ---
    accel_f = alpha * accel_med + (1 - alpha) * accel_f
    gyro_f  = alpha * gyro_med  + (1 - alpha) * gyro_f
    mag_f   = alpha * mag_med   + (1 - alpha) * mag_f

    accel    = accel_f
    gyro_rad = gyro_f
    mag      = mag_f

    accel = np.array([statistics.median(accel_buf[i]) for i in range(3)])
    gyro_rad = np.array([statistics.median(gyro_buf[i]) for i in range(3)])
    mag  = np.array([statistics.median(mag_buf[i]) for i in range(3)])

    # -------- Added Low Pass Filter --------
    accel_lp = lp_alpha * accel + (1 - lp_alpha) * accel_lp
    gyro_lp  = lp_alpha * gyro_rad + (1 - lp_alpha) * gyro_lp
    mag_lp   = lp_alpha * mag + (1 - lp_alpha) * mag_lp

    accel = accel_lp
    gyro_rad = gyro_lp
    mag = mag_lp
    # ---------------------------------------

    # Feed into Madgwick filter
    ahrs.update(gyro_rad, accel, mag)

    # Get quaternion output
    q = ahrs.quaternion

    # --- Publish quaternion to ROS2 ---
    now = node.get_clock().now().to_msg()
    imu_msg.header.stamp = now
    imu_msg.header.frame_id = "imu_link"

    imu_msg.orientation.w = float(q[0])
    imu_msg.orientation.x = float(q[1])
    imu_msg.orientation.y = float(q[2])
    imu_msg.orientation.z = float(q[3])

    publisher.publish(imu_msg)

    # --- TF Broadcast (world -> imu_link) ---
    t = TransformStamped()

    t.header.stamp = now
    t.header.frame_id = "world"
    t.child_frame_id = "imu_link"

    t.transform.translation.x = 0.0
    t.transform.translation.y = 0.0
    t.transform.translation.z = 0.0

    t.transform.rotation.w = float(q[0])
    t.transform.rotation.x = float(q[1])
    t.transform.rotation.y = float(q[2])
    t.transform.rotation.z = float(q[3])

    tf_broadcaster.sendTransform(t)

    rclpy.spin_once(node, timeout_sec=0.001)

    # Convert to Euler angles (roll, pitch, yaw) in degrees
    roll  = np.arctan2(2*(q[0]*q[1] + q[2]*q[3]), 1 - 2*(q[1]**2 + q[2]**2))
    pitch = np.arcsin (2*(q[0]*q[2] - q[3]*q[1]))
    yaw   = np.arctan2(2*(q[0]*q[3] + q[1]*q[2]), 1 - 2*(q[2]**2 + q[3]**2))

    roll  = np.degrees(roll)
    pitch = np.degrees(pitch)
    yaw   = np.degrees(yaw)

    print(f"Roll: {roll:7.2f}°  Pitch: {pitch:7.2f}°  Yaw: {yaw:7.2f}°  |  Q: [{q[0]:.3f}, {q[1]:.3f}, {q[2]:.3f}, {q[3]:.3f}]")