# Sensor Fusion for 9-DoF Orientation Estimation
This repository implements real-time orientation estimation using IMU and magnetometer data with the Madgwick sensor fusion algorithm. The system reads raw sensor data, performs fusion to compute orientation as quaternions, and publishes the result to ROS2 topics for robotic applications.
This project implements the Madgwick filter to fuse:

- Accelerometer data
- Gyroscope data
- Magnetometer data

The resulting orientation is represented as a quaternion and published to ROS2.

## Features

- Real-time IMU data acquisition via serial communication
- Madgwick sensor fusion algorithm
- Quaternion-based orientation estimation
- ROS2 IMU message publishing
- TF broadcasting for visualization
- Compatible with RViz for orientation visualization

## System Architecture

IMU Sensor → Serial Communication → Madgwick Filter → Quaternion Orientation → ROS2 Topics → Visualization (RViz)
