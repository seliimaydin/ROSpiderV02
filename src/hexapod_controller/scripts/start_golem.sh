#!/bin/bash

# Workspace kök dizini (bu script: <WS>/src/hexapod_controller/scripts/)
WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"

# Kullanım: start_golem.sh [greenhouse|maze]  (varsayılan: greenhouse)
WORLD="${1:-greenhouse}"
case "$WORLD" in
    greenhouse) SPAWN="-x -0.9 -y 0.75 -z 0.01 -Y -1.5708" ;;
    maze)       SPAWN="-x -3.0 -y -4.0 -z 0.01" ;;
    *) echo "Bilinmeyen dünya: $WORLD (greenhouse veya maze)"; exit 1 ;;
esac
WORLD_PATH="$WS_DIR/src/hexapod_gazebo/worlds/$WORLD.world"

source /opt/ros/humble/setup.bash

if [ ! -d "$WS_DIR/install" ]; then
    echo "Install klasörü bulunamadı, derleme yapılıyor..."
    (cd "$WS_DIR" && colcon build --symlink-install)
fi

# Hata oluştuğu an scripti durdur
set -e

echo "--- Golem Başlatma Protokolü Aktif ---"

# 1. Temizlik
pkill -9 gzserver || true
pkill -9 gzclient || true
pkill -9 robot_state_publisher || true

source "$WS_DIR/install/setup.bash"

# 2. Gazebo Server (Buraya dünyayı ekledik!)
echo "--- Gazebo Labirent Dünyası ile Başlatılıyor ---"
ros2 launch gazebo_ros gzserver.launch.py world:=$WORLD_PATH &
sleep 5

# 3. Robot State Publisher
ros2 run robot_state_publisher robot_state_publisher --ros-args -p robot_description:="$(xacro $WS_DIR/src/hexapod_description/urdf/hexapod_model.xacro)" &
sleep 2

# 4. Robotu Spawn Et
echo "--- Robot spawn ediliyor ---"
# Yeni Hali:
if ! ros2 run gazebo_ros spawn_entity.py -topic robot_description -entity Golem $SPAWN; then    echo "HATA: Robot spawn edilemedi! Durduruluyor."
    exit 1
fi

sleep 5

# 5. Kontrolcüler
echo "--- Kontrolcüler yükleniyor ---"
ros2 run controller_manager spawner joint_state_broadcaster || { echo "Broadcaster hatası!"; exit 1; }
ros2 run controller_manager spawner hexapod_joint_group_controller || { echo "Controller hatası!"; exit 1; }

# Servolar torksuz başladığı için robot çöker; 1 saniyede ayakta duruş pozuna kaldır
echo "--- Robot ayağa kalkıyor ---"
J="[coxa_joint_RF,femur_joint_RF,tibia_joint_RF,coxa_joint_LF,femur_joint_LF,tibia_joint_LF,coxa_joint_RM,femur_joint_RM,tibia_joint_RM,coxa_joint_LM,femur_joint_LM,tibia_joint_LM,coxa_joint_RR,femur_joint_RR,tibia_joint_RR,coxa_joint_LR,femur_joint_LR,tibia_joint_LR]"
STANCE="0,-0.33,2.018,0,-0.33,2.018,0,-0.33,2.018,0,-0.33,2.018,0,-0.33,2.018,0,-0.33,2.018"
ros2 topic pub --once /hexapod_joint_group_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory \
    "{joint_names: $J, points: [{positions: [$STANCE], time_from_start: {sec: 1}}]}" > /dev/null

# 6. Gazebo Client
export DISPLAY=${DISPLAY:-:1}
export QT_X11_NO_MITSHM=1
export __NV_PRIME_RENDER_OFFLOAD=1
export __GLX_VENDOR_LIBRARY_NAME=nvidia
gzclient