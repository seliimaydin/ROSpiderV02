# Commands

All ROS commands run inside the container; every new terminal:
```bash
distrobox enter rospider
cd <repo root>   # path differs per developer
source install/setup.bash
```
From the host (non-interactive): `distrobox enter rospider -- bash -lc '<cmd>'` (do not rely on `$VAR` expansion in the outer quotes; host expands it).

- Build: `colcon build --symlink-install` (needed after C++/xacro/launch/yaml changes; single pkg: `--packages-select <pkg>`).
- Env check: `./scripts/verify_venv.sh` (ROS_DISTRO, talker/listener, X11, GPU).
- Sim, one command: `ros2 launch hexapod_controller sim.launch.py planner:=astar|dijkstra|dlite|rrtstar|none world:=greenhouse|maze gui:=true|false`.
- Sim, 3 terminals in order (alternative):
  1. `./src/hexapod_controller/scripts/start_golem.sh` (wait for "Kontrolcüler yükleniyor")
  2. `python3 src/hexapod_controller/walker.py`
  3. `cd src/hexapod_controller && python3 astar_planner.py` (or dijkstra/dlite/rrtstar/odom_brute_force)
- Gait params: `python3 src/hexapod_controller/walker.py --ros-args -p period:=1.0 -p step_height:=0.025` (names in `mem:hexapod_controller/core`).
- Tests (no ROS, host or container): `python3 -m pytest src/hexapod_controller/test`.
- Reset run: restart `start_golem.sh` (it pkills old Gazebo), then restart walker + planner.
- Stuck Gazebo: `pkill -9 gzserver; pkill -9 gzclient`.
- Debug: `ros2 topic list` (expect /odom /scan /cmd_vel), `ros2 topic echo /cmd_vel`, `ros2 control list_controllers`.
- Same-LAN isolation: `export ROS_DOMAIN_ID=<unique>`; CSV owner override: `export ROSPIDER_USER=<name>`.
