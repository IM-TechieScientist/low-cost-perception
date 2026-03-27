# Low-Cost EV Perception Workspace

This is a ROS2 workspace for a low-cost perception system for small EV robots by replacing expensive LiDAR and depth-camera-heavy stacks with commodity sensors plus vision and SLAM.

## Three-Pronged Architecture

### 1) Odometry from a Downward USB Webcam using Optical Flow

Odometry is the robot's estimate of how far it moved and how much it rotated over time. It is important for control, mapping and localization.

This project uses dense optical flow (Farneback) on a camera facing the ground, fits an affine flow model to separate translation and yaw components and then integrates motion into 2D pose and publishes odom and TF.

Common odometry sources such as high quality wheel encoders, LiDAR odometry or depth camera VIO are very expensive 

### 2) Mapping and Localization with ORB-SLAM3 (Monocular)

Global consistency is handled by ORB-SLAM3 in monocular mode through a ROS2 C++ plus Python bridge.

The integration is as follows;

- Python camera node performs frame capture, grayscale conversion and timestamp publishing
- C++ SLAM node handles ORB-SLAM3 initialization and tracking
- A startup handshake synchronizes runtime settings before frame streaming
- Vocabulary and camera settings are givn as parameters

This provides keyframe based tracking and loop closure capable mapping at MUCH lower sensor cost than stereo/depth pipelines.

### 3) DIY lidar using ToF as Obstacle Layer

Near field safety is handled by an 8x8 ToF array (VL53L5), projected into a PointCloud2 stream and is filtered by a safety gate before motor commands are applied.

An 8x8 depth grid enables spatial filtering and more reliable obstacle confirmation reducing false triggers while still enforcing hard stops.

## Demo Behavior

The robot is keyboard teleop driven, but motion commands pass through the safety layer:

- teleop command -> safety gate -> actual command -> motor PWM
- if obstacle is confirmed, motion is overridden to zero

This gives a practical semi-autonomous safety behavior for demo.

## Why This Stack

Instead of expensive sensors, this design achieves a significant functionality percentage by using cheap devices:

- low cost visual odometry
- monocular SLAM for mapping/localization structure
- LIDAR like functionality using ToF array for immediate collision prevention

The result is a low cost perception stack for EVs and robotics.