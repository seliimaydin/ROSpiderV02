# ROSpiderV02 core

ROS 2 Humble + Gazebo Classic agricultural hexapod ("Golem") sim. Repo root == colcon workspace (`src/` = packages; `build/ install/ log/` gitignored).
Docs/comments/log strings mostly Turkish; commits/PRs English.

## Active sim pipeline (what actually runs)
planner (`/odom`,`/scan` → `/cmd_vel`, `/planned_path`) → `walker.py` (`/cmd_vel` → `/hexapod_joint_group_controller/commands` Float64MultiArray[18]) → Gazebo.
- Launched by `src/hexapod_controller/scripts/start_golem.sh`, not by a launch file: gzserver with `hexapod_gazebo/worlds/maze.world`, RSP from `hexapod_description/urdf/hexapod_model.xacro`, spawn entity `Golem` at (-3,-4,0.5), spawners `joint_state_broadcaster` + `hexapod_joint_group_controller`, then gzclient. Kills old gzserver/gzclient/RSP first.
- Robot model actually used: `hexapod_model.xacro` (also used by `hexapod_gazebo/launch/*.launch.py`, `view_model.launch.py`). It points ros2_control at `hexapod_gazebo/config/phantomx_control.yaml`. `hexapod.urdf.xacro`, `phantomX_model.xacro`, `razbot_model.xacro`, `hexapod_control/config/controllers.yaml` (`forward_position_controller`, different joint names) are alternative/unused paths.
- `/odom` = ground-truth `gazebo_ros_p3d` on `base_footprint` in world frame (small gaussian noise); `/scan` = 360-sample ray lidar on `lidar_link`, range 0.3–12 m.

## Planner/walker details: `mem:hexapod_controller/core`

## Other packages
- `hexapod_controller` C++ (`hexapod_controller_node`, libs control/gait/ik/servo_driver, dynamixel_sdk) = real-robot servo path; never run alongside `walker.py` in sim.
- `hexapod_bringup`, `hexapod_navigation`: inherited from upstream hexapod_ros (Kevin Ochs); contain ROS1-style XML `.launch` files and Nav2 deps; not part of sim pipeline.
- `hexapod_msgs`: custom msgs (LegJoints, LegsJoints, RPY, Pose, Sounds, FeetPositions).
- `hexapod_teleop_joystick`: C++ joystick teleop.
- `docs/`: setup/run/git guides (`00_`,`01_`,`02_`) + algorithm flowcharts (mermaid md/svg).

## Related memories
- Stack, versions, env (distrobox, Jazzy host conflict): `mem:tech_stack`
- Build/run/sim commands: `mem:suggested_commands`
- Code style, git/branch/CSV rules: `mem:conventions`
- What to verify before declaring a task done: `mem:task_completion`
