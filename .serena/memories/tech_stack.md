# Tech stack

- ROS 2 Humble (Ubuntu 22.04 only), Gazebo Classic 11 via `gazebo_ros`, `gazebo_ros2_control`, ros2_control `joint_trajectory_controller/JointTrajectoryController` on the effort interface (PID → torque, update 1000 Hz).
- Build: colcon; ament_cmake for all packages except `hexapod_control` (ament_python). C++17. No Python package/ venv; planners use rclpy + numpy only.
- Host is Ubuntu 24.04 with ROS Jazzy; Humble runs in distrobox container `rospider` (`scripts/setup_distrobox.sh`, `--nvidia` if GPU). Host ~/.bashrc must branch on `$CONTAINER_ID == rospider` to strip Jazzy env before sourcing Humble; otherwise "ROS_DISTRO was set to 'jazzy'" errors.
- Edit on host (VS Code/git); build and run only inside the container. Host shell has no `ros2`/`colcon` for Humble.
- C++ real-robot path depends on `dynamixel_sdk`.
- CI: `.github/workflows/ci.yml` (container `ros:humble`, colcon build + pytest). Tests: pytest for pure logic in `src/hexapod_controller/test/` (`mem:task_completion`). No linters or formatters.
