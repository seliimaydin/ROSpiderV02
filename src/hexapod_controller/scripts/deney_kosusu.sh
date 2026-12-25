#!/bin/bash
# Serada arayüzsüz tek bir ölçüm koşusu: Gazebo + walker + planlayıcı + ayak payı ölçümü, hedefe varınca hepsini kapatır.
#
# Kullanım (rospider konteynerinde): deney_kosusu.sh <astar|dijkstra|dlite|rrtstar> <cikti_klasoru> [engel|duz] [ros parametreleri]
#   engel: robot ana yoldayken hedef koridorunun ağzına kutu konur (engel_koy.py)
#   ros parametreleri: planlayıcıya aynen geçer, örneğin -p lookahead:=0.25
# YUVA=1..3 ile aynı anda en fazla üç koşu yapılabilir: her yuvanın ROS alanı, Gazebo portu ve planlayıcı
# çekirdeği ayrıdır (i5-13500H'nin hızlı çekirdekleri), böylece planlama süreleri birbirini etkilemez.
PLANNER=$1; OUT=$2; MODE=$3; YUVA=${YUVA:-1}
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"; C=$WS/src/hexapod_controller
[ -f "$C/${PLANNER}_planner.py" ] && [ -n "$OUT" ] || { sed -n 4,5p "$0"; exit 1; }
mkdir -p "$OUT" && cd "$OUT" || exit 1
[ -e iz.csv ] && { echo "$OUT dolu; eski ölçümün üstüne yazılmaz"; exit 1; }
unset AMENT_PREFIX_PATH ROS_DISTRO
source /opt/ros/humble/setup.bash; source "$WS/install/setup.bash"
export ROS_DOMAIN_ID=$((70 + YUVA)) ROS_LOCALHOST_ONLY=1 GAZEBO_MASTER_URI=http://localhost:$((11400 + YUVA))
export ROSPIDER_USER=olcum PYTHONUNBUFFERED=1 PYTHONDONTWRITEBYTECODE=1
BOX=0.3,-0.30,0.40,0.05; TRIGGER_X=-0.35

# Yalnızca burada başlatılan süreç grupları kapatılır
P=(); bg() { local log=$1; shift; setsid "$@" >"$log" 2>"$log.err" & P+=($!); }
cleanup() {
    for p in "${P[@]}"; do kill -INT -- -"$p" 2>/dev/null; done; sleep 4
    for p in "${P[@]}"; do kill -KILL -- -"$p" 2>/dev/null; done
}
trap cleanup EXIT
taskset -cp 6-15 $$ >/dev/null

# Gürültüsüz konum için dünyanın eklentili kopyası
sed 's#^  <world name=.*#&\n    <plugin name="gazebo_ros_state" filename="libgazebo_ros_state.so"><update_rate>50</update_rate></plugin>#' \
    "$WS/src/hexapod_gazebo/worlds/greenhouse.world" > dunya.world
bg gazebo.log ros2 launch gazebo_ros gzserver.launch.py world:="$PWD/dunya.world"; sleep 5
bg rsp.log ros2 run robot_state_publisher robot_state_publisher --ros-args \
    -p robot_description:="$(xacro "$WS/src/hexapod_description/urdf/hexapod_model.xacro")"; sleep 2
{ timeout 60 ros2 run gazebo_ros spawn_entity.py -topic robot_description -entity Golem -x -0.9 -y 0.75 -z 0.01 -Y -1.5708 &&
  sleep 5 && timeout 60 ros2 run controller_manager spawner joint_state_broadcaster &&
  timeout 60 ros2 run controller_manager spawner hexapod_joint_group_controller; } >kurulum.log 2>&1 ||
    { echo "$PLANNER: kurulum hatası, $OUT/kurulum.log"; exit 1; }
eval "$(grep -E '^(J|STANCE)=' "$C/scripts/start_golem.sh")"
timeout 30 ros2 topic pub --once /hexapod_joint_group_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory \
    "{joint_names: $J, points: [{positions: [$STANCE], time_from_start: {sec: 1}}]}" >/dev/null; sleep 2
bg walker.log python3 "$C/walker.py"; sleep 2

if [ "$MODE" = engel ]; then
    bg engel.json python3 "$C/scripts/engel_koy.py" $BOX $TRIGGER_X; E=$!
    bg ayak.json python3 "$C/scripts/ayak_payi_olc.py" dunya.world iz.csv $BOX; A=$!
else
    bg ayak.json python3 "$C/scripts/ayak_payi_olc.py" dunya.world iz.csv; A=$!
fi
sleep 2
bg planner.log taskset -c $((2 * (YUVA - 1))) python3 "$C/${PLANNER}_planner.py" --ros-args "${@:4}"; L=$!
for _ in $(seq 180); do sleep 1; [ -f gorev_olcum.csv ] && break; done
[ -f gorev_olcum.csv ] || { kill -INT $L; sleep 3; }          # süre doldu: Basari=0 satırı yazılır
sleep 1; kill -INT $A $E; wait $A $E
echo "$PLANNER $(tail -1 gorev_olcum.csv) $(cat engel.json 2>/dev/null)"
