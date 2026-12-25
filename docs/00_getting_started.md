# 🕷️ ROSpider: Kurulum Rehberi

![ROS2](https://img.shields.io/badge/ROS2-Humble-blue?style=for-the-badge&logo=ros&logoColor=white)
![Gazebo](https://img.shields.io/badge/Gazebo-Classic-orange?style=for-the-badge&logo=gazebo&logoColor=white)
![Status](https://img.shields.io/badge/Status-Development-yellow?style=for-the-badge)

Proje **ROS 2 Humble + Gazebo Classic** ile çalışır. Bunlar yalnızca Ubuntu 22.04'te kurulabilir.

* **Ubuntu 22.04 kullanıyorsanız:** "B. Doğrudan kurulum" bölümüne geçin.
* **Ubuntu 24.04 kullanıyorsanız:** "A. Distrobox ile kurulum" bölümünü izleyin. Distrobox, mevcut sisteminizin içinde bir 22.04 ortamı açar. Ev klasörünüz, ekranınız ve ekran kartınız paylaşılır, yani programlar normal kurulumla neredeyse aynı hızda çalışır.

---

## A. Distrobox ile kurulum (Ubuntu 24.04)

### 1. Distrobox'ı kurun (bir kez)

```bash
sudo apt update && sudo apt install -y distrobox podman
```

### 2. Projeyi indirin ve ortamı kurun (bir kez, 30–60 dk)

```bash
git clone https://github.com/seliimaydin/ROSpiderV02.git
cd ROSpiderV02
./scripts/setup_distrobox.sh
```

Betik şunları yapar:

* `rospider` adında bir Ubuntu 22.04 ortamı oluşturur. NVIDIA kart varsa ortamı GPU desteğiyle açar.
* İçine ROS 2 Humble'ı, Gazebo Classic'i ve projenin ihtiyaç duyduğu tüm paketleri kurar.

### 3. `~/.bashrc` ayarı (ana sistemde ROS Jazzy kuruluysa)

Distrobox ev klasörünüzü ve ana sistemin ortam değişkenlerini container'a taşır. Bu yüzden `~/.bashrc` container içinde de çalışır, Jazzy'nin yolları da container'a geçer. Dosyada `source /opt/ros/jazzy/setup.bash` satırı varsa, bu satırı şununla değiştirin:

```bash
if [ "$CONTAINER_ID" = "rospider" ]; then
    # Ana sistemden gelen Jazzy/Gazebo Harmonic degiskenlerini temizle
    unset ROS_DISTRO ROS_VERSION ROS_PYTHON_VERSION AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH GZ_SIM_RESOURCE_PATH GZ_CONFIG_PATH
    for v in PATH LD_LIBRARY_PATH PYTHONPATH; do
        export $v="$(printf '%s' "${!v}" | tr ':' '\n' | grep -v '/opt/ros/jazzy' | paste -sd:)"
    done
    source /opt/ros/humble/setup.bash
else
    source /opt/ros/jazzy/setup.bash
fi
```

Kontrol için container içinde `echo $ROS_DISTRO` komutu `humble` yazmalı, `env | grep jazzy` ise hiçbir şey yazmamalı.

> Not: `distrobox enter rospider -- bash -ic 'echo $ROS_DISTRO'` ile test etmeyin. distrobox `$` ifadelerini ana sistemde açtığı için yanlışlıkla `jazzy` gösterir.

Ana sistemde ROS kurulu değilse yalnızca şunu ekleyin:

```bash
[ "$CONTAINER_ID" = "rospider" ] && source /opt/ros/humble/setup.bash
```

### 4. Günlük kullanım

```bash
distrobox enter rospider          # 22.04 ortamına girer (terminal istemi değişir)
cd ~/.../ROSpiderV02
colcon build --symlink-install
source install/setup.bash
ros2 launch hexapod_controller sim.launch.py planner:=astar
```

Kod düzenleme (VS Code, git vb.) ana sistemde normal şekilde yapılır. Container yalnızca derlemek ve çalıştırmak içindir. İkisi aynı klasörü görür.

---

## B. Doğrudan kurulum (Ubuntu 22.04)

1. ROS 2 Humble'ı kurun: [Resmi rehber](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html)
2. Projenin paketlerini kurun:

```bash
sudo apt install -y \
    ros-humble-desktop-full \
    python3-colcon-common-extensions git mesa-utils \
    ros-humble-xacro ros-humble-ros-gz \
    ros-humble-joint-state-broadcaster ros-humble-forward-command-controller \
    ros-humble-joint-state-publisher-gui ros-humble-robot-state-publisher \
    ros-humble-gazebo-ros ros-humble-gazebo-ros-pkgs ros-humble-gazebo-ros2-control \
    ros-humble-ros2-control ros-humble-ros2-controllers ros-humble-ros2controlcli \
    ros-humble-dynamixel-sdk
echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc
```

3. Derleyip çalıştırın: A.4'teki komutları `distrobox enter` olmadan kullanın.

---

## Ortak notlar

* Repo'nun kök klasörü aynı zamanda colcon workspace'idir. `build/`, `install/` ve `log/` klasörleri `.gitignore` içindedir. Her kişi kendi bilgisayarında derler.
* Aynı Wi-Fi'de ikiniz aynı anda simülasyon çalıştırıyorsanız, birbirinizin topic'lerini görmemek için farklı bir domain kullanın: `export ROS_DOMAIN_ID=<0-101 arası farklı sayılar>`
* Ortamı test etmek için: `./scripts/verify_venv.sh`

### 🛑 Hata giderme

1. **"ROS_DISTRO was set to 'jazzy' before"**: A.3'teki `~/.bashrc` ayarı yapılmamış.
2. **"Package 'ament_cmake' not found"**: ROS yüklenmemiş. `source /opt/ros/humble/setup.bash` çalıştırın.
3. **"Launch file not found"**: Yeniden derleyin (`colcon build --symlink-install`), ardından `source install/setup.bash` çalıştırın.
4. **Robot modeli/mesh'ler görünmüyor**: `source install/setup.bash` yapıldığından emin olun. xacro dosyaları yolları `$(find paket_adi)` ile bulur.
5. **Gazebo yavaş / ekran kartı kullanılmıyor**: Container içinde `glxinfo -B | grep renderer` çalıştırın. NVIDIA görünmüyorsa ortamı `--nvidia` ile yeniden oluşturun: `distrobox rm rospider`, ardından `./scripts/setup_distrobox.sh`.
6. **Kurulumda "Invalid cross-device link" (libboost)**: Bilinen bir `--nvidia` sorunu. Betik bunu otomatik düzeltir, betiği tekrar çalıştırın.
