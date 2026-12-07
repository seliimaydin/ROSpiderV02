#!/bin/bash
# ROSpider gelistirme ortami: Ubuntu 22.04 + ROS 2 Humble + Gazebo Classic (distrobox icinde)
# Ana sistemde (container DISINDA) calistirin:  ./scripts/setup_distrobox.sh
# On kosul: sudo apt install -y distrobox podman
set -e

BOX=rospider

if ! command -v distrobox >/dev/null; then
    echo "distrobox bulunamadi. Once: sudo apt install -y distrobox podman"
    exit 1
fi

# NVIDIA kart varsa GPU destegiyle olustur
NVIDIA_FLAG=""
if command -v nvidia-smi >/dev/null && nvidia-smi >/dev/null 2>&1; then
    NVIDIA_FLAG="--nvidia"
    echo "NVIDIA kart bulundu, --nvidia ile olusturuluyor."
fi

if ! distrobox list | grep -q " $BOX "; then
    distrobox create --name "$BOX" --image docker.io/library/ubuntu:22.04 $NVIDIA_FLAG --yes
fi

# Container icinde calisacak kurulum adimlari
INNER=$(mktemp)
cat > "$INNER" <<'EOF'
#!/bin/bash
set -e
export DEBIAN_FRONTEND=noninteractive

# --nvidia, ana sistemdeki adinda "nvidia" gecen Boost basliklarini da baglar;
# bu, libboost kurulumunu bozar ("Invalid cross-device link"). Baglantilari kaldir.
for f in $(awk '{print $5}' /proc/self/mountinfo | grep '^/usr/include/boost/' || true); do
    sudo umount "$f" || true
done

sudo -E apt-get update
sudo -E apt-get install -y curl gnupg lsb-release locales
sudo locale-gen en_US.UTF-8
# Not: universe deposu ubuntu:22.04 imajinda zaten acik (add-apt-repository --nvidia ile hata veriyor)
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu jammy main" \
    | sudo tee /etc/apt/sources.list.d/ros2.list
sudo -E apt-get update
sudo -E apt-get -f install -y
sudo -E apt-get install -y \
    ros-humble-desktop-full \
    python3-colcon-common-extensions git mesa-utils \
    ros-humble-xacro ros-humble-ros-gz \
    ros-humble-joint-state-broadcaster ros-humble-forward-command-controller \
    ros-humble-joint-state-publisher-gui ros-humble-robot-state-publisher \
    ros-humble-gazebo-ros ros-humble-gazebo-ros-pkgs ros-humble-gazebo-ros2-control \
    ros-humble-ros2-control ros-humble-ros2-controllers ros-humble-ros2controlcli \
    ros-humble-dynamixel-sdk
echo "=== Kurulum tamamlandi ==="
EOF
chmod +x "$INNER"
distrobox enter "$BOX" -- "$INNER"
rm -f "$INNER"

echo
echo "Hazir. Ortama girmek icin: distrobox enter $BOX"
echo "ONEMLI: ~/.bashrc icinde 'source /opt/ros/jazzy/setup.bash' varsa docs/00_getting_started.md'deki ayari yapin."
