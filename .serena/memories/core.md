# ROSpiderV02 core

ROS 2 Humble + Gazebo Classic agricultural hexapod ("Golem") sim. Repo root == colcon workspace (`src/` = packages; `build/ install/ log/` gitignored).
Docs/comments/log strings mostly Turkish; commits/PRs English.

## Active sim pipeline (what actually runs)
planner (`/odom`,`/scan` → `/cmd_vel`, `/planned_path`) → `walker.py` + `gait_core.py` (`/cmd_vel` → IK tripod gait at 50 Hz → `/hexapod_joint_group_controller/joint_trajectory` JointTrajectory, 18 joints, one point at 20 ms) → Gazebo.
- Launched by `hexapod_controller/launch/sim.launch.py` (Gazebo + robot + walker + planner; each step starts when the previous process exits, any failure or a closed Gazebo window shuts all down; maze planner params and spawn poses in its `WORLDS`; CSVs go to `src/hexapod_controller` with symlink install). Alternative without walker/planner: `src/hexapod_controller/scripts/start_golem.sh`. Both: gzserver with `hexapod_gazebo/worlds/<arg>.world` (arg `greenhouse` default, or `maze`), RSP from `hexapod_description/urdf/hexapod_model.xacro`, spawn entity `Golem` at (-0.9,0.75,0.01) yaw -π/2 in greenhouse, (-3,-4,0.01) in maze (higher drops make the light robot bounce), spawners `joint_state_broadcaster` + `hexapod_joint_group_controller`, one stance trajectory (servos start without torque, robot slumps until then), then gzclient. Kills old gzserver/gzclient/RSP first.
- Robot model actually used: `hexapod_model.xacro` (also used by `hexapod_gazebo/launch/*.launch.py`, `view_model.launch.py`). It points ros2_control at `hexapod_gazebo/config/phantomx_control.yaml`. Those launch files still spawn at z=0.15–0.2 and send no stance trajectory, so with the light mwilmar model only `sim.launch.py` and `start_golem.sh` give a standing robot.
- Model = printed robot: mwilmar "Remix body for Hexapod" meshes (`meshes/mwilmar/`, CC BY, right legs B parts, left A), measured joint offsets (shield placement and femur mesh orientation are visual estimates), 665 g total, MG90S servos. Joints are torque-driven like servos: `joint_trajectory_controller` with effort interface + PID, effort limit 0.176 N·m, damping 0.0168 (= no-load 10.47 rad/s), `implicitSpringDamper`. Needs ODE `world` solver in `maze.world` (default `quick` explodes with 5 g links). gazebo_ros2_control 0.4.10 position interface teleports joints, so it cannot model servos. `phantomX_model.xacro` still uses the position interface and no longer matches the shared yaml. `hexapod.urdf.xacro`, `phantomX_model.xacro`, `razbot_model.xacro`, `hexapod_control/config/controllers.yaml` (`forward_position_controller`, different joint names) are alternative/unused paths.
- `/odom` = ground-truth `gazebo_ros_p3d` on `base_footprint` in world frame (small gaussian noise); `/scan` = 360-sample ray lidar on `lidar_link`, range 0.05–12 m. The real robot has no lidar: sim-only, ~massless, invisible, 0.4 m above base_link so rays do not hit the floor when the body sways. Maze walls are 0.5 m, greenhouse walls 0.7 m tall; greenhouse beds look 0.2 m tall but collide up to 0.7 m (invisible) so the lidar sees them; an obstacle lower than ~0.45 m would be invisible to it.
- `greenhouse.world` (default course): robot-scale strawberry greenhouse, inside x ±1.125, y ±1.425 m; six raised soil beds (0.15 × 0.75 m, 0.2 m visual, 0.7 m invisible collision) at x ∈ {-0.6, 0, 0.6}, y = ±0.6, none touching a wall, so every passage (perimeter, side/middle aisles, main walkway at y = 0) is 0.45 m and several routes exist; start (-0.9,0.75) facing -y, goal (0.3,-0.6), shortest route ~2.55 m with two turns. Only walls and beds collide; steel frame/arches, soil, door, strawberries are visual. `maze.world` = old 10 × 10 m course for the PhantomX-size robot, kept for comparison.

## Planner/walker details: `mem:hexapod_controller/core`

## Other packages
- `hexapod_controller` C++ (`hexapod_controller_node`, libs control/gait/ik/servo_driver, dynamixel_sdk) = real-robot servo path; never run alongside `walker.py` in sim.
- `hexapod_bringup`, `hexapod_navigation`: inherited from upstream hexapod_ros (Kevin Ochs); contain ROS1-style XML `.launch` files and Nav2 deps; not part of sim pipeline.
- `hexapod_msgs`: custom msgs (LegJoints, LegsJoints, RPY, Pose, Sounds, FeetPositions).
- `hexapod_teleop_joystick`: C++ joystick teleop.
- `docs/`: setup/run/git guides (`00_`,`01_`,`02_`), project review report `03_proje_inceleme_raporu.md` (findings, tech debt, dependency-ordered recommendations; update it in the same PR when a change closes or alters a finding/recommendation) + algorithm flowcharts (mermaid md/svg).

## Related memories
- Stack, versions, env (distrobox, Jazzy host conflict): `mem:tech_stack`
- Build/run/sim commands: `mem:suggested_commands`
- Code style, git/branch/CSV rules: `mem:conventions`
- What to verify before declaring a task done: `mem:task_completion`
