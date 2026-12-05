# Gazebo integration

`gz_base` retains the reference C++ RobotBase -> Controller -> Actuator/Sensor -> gz_module structure.
The seven original hardware modules are restored; `gz_joint_actuator` adds roll / big-yaw position transport.
`gz_plugins` supplies OmniDrive, ProjectileShooter and LightBarController.
`gz_cam` uses `interfaces/srv/GetCameraInfo`.
`gz_bridge` retains pose bridging and a single-robot RFID bitfield adapter.
Model resources are installed by `simulator`; custom ROS messages come from `LFSentryCommon27/interfaces`.
See the top-level README for the reference-style launch hierarchy and placeholder model limitations.
