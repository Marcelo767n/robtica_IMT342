#!/usr/bin/env bash
# Repara ROS 2 Jazzy + Python 3.12 después de actualizar la laptop de Ubuntu 24.04 (noble) a 26.04 (resolute).
#
# Qué pasó (27/11/2026): la actualización a 26.04 desactivó el repositorio de ROS (ros2.list.disabled) y
# Python 3.12 ya no está en los repositorios de 26.04. Al no tener origen, `apt autoremove` los vio como
# sobrantes y quitó python3.12 (rompe ~/ros_py312), 124 paquetes ros-jazzy-* (ros2 CLI, launch…), matplotlib,
# scipy, sympy y fuentes de LaTeX.
#
# Qué hace:
#   1. Vuelve a activar el repositorio de ROS 2 (noble) y añade el de Ubuntu noble con prioridad BAJA (100):
#      solo se usa para lo que no existe en 26.04 (python3.12 y pocas dependencias), nunca reemplaza nada.
#   2. Reinstala exactamente lo que quitó el autoremove (sin núcleos viejos ni paquetes de escritorio ajenos).
#   3. Marca ros-jazzy-* y python3.12 como instalados a mano para que otro `apt autoremove` no los vuelva a quitar.
#   4. Comprueba ~/ros_py312, rclpy, ros2 y matplotlib.
# Se ejecuta como usuario normal; pide la contraseña de sudo para apt.
set -euo pipefail

sudo tee /etc/apt/sources.list.d/ros2-jazzy.sources >/dev/null <<'EOF'
# ROS 2 Jazzy (compilado para noble), usado en Ubuntu 26.04 — ver proyecto/scripts/reparar_ros_jazzy_ubuntu2604.sh
Types: deb
URIs: http://packages.ros.org/ros2/ubuntu
Suites: noble
Components: main
Architectures: amd64
Signed-By: /usr/share/keyrings/ros-archive-keyring.gpg
EOF

sudo tee /etc/apt/sources.list.d/ubuntu-noble-ros.sources >/dev/null <<'EOF'
# Ubuntu 24.04 solo como respaldo de ROS Jazzy (python3.12…); prioridad baja en preferences.d/noble-baja
Types: deb
URIs: http://archive.ubuntu.com/ubuntu/
Suites: noble noble-updates noble-security
Components: main universe
Architectures: amd64
Signed-By: /usr/share/keyrings/ubuntu-archive-keyring.gpg
EOF

sudo tee /etc/apt/preferences.d/noble-baja >/dev/null <<'EOF'
# Los paquetes de noble solo se instalan si no existen en 26.04; nunca reemplazan a los del sistema.
Package: *
Pin: release n=noble
Pin-Priority: 100

Package: *
Pin: release n=noble-updates
Pin-Priority: 100

Package: *
Pin: release n=noble-security
Pin-Priority: 100
EOF

sudo apt-get update

PAQUETES=(
  python3.12 python3.12-minimal python3.12-venv
  python3-matplotlib python3-scipy python3-sympy python3-mpmath python3-contourpy python3-cycler
  python3-kiwisolver python3-fonttools python3-ufolib2 python3-unicodedata2 python3-zopfli python3-lz4
  python3-appdirs python3-platformdirs python3-pooch python3-tqdm python3-pytz python3-tz python3-decorator
  python3-deprecated python3-wrapt python3-fs python3-gi-cairo python3-mpi4py python3-pydot python3-pykdl
  python3-pyqt5 python3-pyqt5.qtsvg python3-pyqt5.sip python3-pyrsistent
  python3-rosdistro-modules python3-rospkg-modules
  cm-super cm-super-minimal texlive-fonts-extra texlive-fonts-extra-links
  ros-jazzy-ros-base ros-jazzy-ros-core ros-jazzy-ros-environment ros-jazzy-ros2cli
  ros-jazzy-ros2cli-common-extensions ros-jazzy-ros2action ros-jazzy-ros2bag ros-jazzy-ros2component
  ros-jazzy-ros2doctor ros-jazzy-ros2interface ros-jazzy-ros2launch ros-jazzy-ros2lifecycle
  ros-jazzy-ros2multicast ros-jazzy-ros2node ros-jazzy-ros2param ros-jazzy-ros2pkg ros-jazzy-ros2plugin
  ros-jazzy-ros2run ros-jazzy-ros2service ros-jazzy-ros2topic
  ros-jazzy-launch ros-jazzy-launch-ros ros-jazzy-launch-xml ros-jazzy-launch-yaml ros-jazzy-launch-testing
  ros-jazzy-launch-testing-ament-cmake ros-jazzy-launch-testing-ros ros-jazzy-osrf-pycommon
  ros-jazzy-rosidl-core-generators ros-jazzy-rosidl-default-generators ros-jazzy-rosidl-generator-rs
  ros-jazzy-rosidl-runtime-py ros-jazzy-sros2 ros-jazzy-sros2-cmake
  ros-jazzy-ament-cmake-auto ros-jazzy-ament-cmake-copyright ros-jazzy-ament-cmake-lint-cmake
  ros-jazzy-ament-cmake-xmllint ros-jazzy-ament-copyright ros-jazzy-ament-lint-auto ros-jazzy-ament-lint-cmake
  ros-jazzy-ament-lint-common ros-jazzy-ament-xmllint
  ros-jazzy-geometry2 ros-jazzy-tf2-bullet ros-jazzy-tf2-eigen ros-jazzy-tf2-eigen-kdl ros-jazzy-tf2-kdl
  ros-jazzy-tf2-sensor-msgs ros-jazzy-tf2-tools ros-jazzy-angles ros-jazzy-python-orocos-kdl-vendor
  ros-jazzy-common-interfaces ros-jazzy-actionlib-msgs ros-jazzy-diagnostic-msgs ros-jazzy-shape-msgs
  ros-jazzy-stereo-msgs ros-jazzy-trajectory-msgs ros-jazzy-pcl-msgs ros-jazzy-example-interfaces
  ros-jazzy-image-geometry ros-jazzy-image-tools ros-jazzy-depthimage-to-laserscan
  ros-jazzy-rosbag2 ros-jazzy-rosbag2-compression ros-jazzy-rosbag2-compression-zstd ros-jazzy-rosbag2-cpp
  ros-jazzy-rosbag2-interfaces ros-jazzy-rosbag2-py ros-jazzy-rosbag2-storage
  ros-jazzy-rosbag2-storage-default-plugins ros-jazzy-rosbag2-storage-mcap ros-jazzy-rosbag2-storage-sqlite3
  ros-jazzy-rosbag2-transport ros-jazzy-mcap-vendor ros-jazzy-sqlite3-vendor ros-jazzy-zstd-vendor
  ros-jazzy-liblz4-vendor ros-jazzy-pybind11-vendor ros-jazzy-sdl2-vendor ros-jazzy-tango-icons-vendor
  ros-jazzy-rclcpp-lifecycle ros-jazzy-lifecycle ros-jazzy-rttest ros-jazzy-tlsf ros-jazzy-tlsf-cpp
  ros-jazzy-joy ros-jazzy-teleop-twist-joy ros-jazzy-teleop-twist-keyboard ros-jazzy-keyboard-handler
  ros-jazzy-turtlesim ros-jazzy-topic-monitor ros-jazzy-composition ros-jazzy-logging-demo
  ros-jazzy-intra-process-demo ros-jazzy-pendulum-control ros-jazzy-pendulum-msgs
  ros-jazzy-quality-of-service-demo-cpp ros-jazzy-quality-of-service-demo-py
  ros-jazzy-demo-nodes-cpp ros-jazzy-demo-nodes-cpp-native ros-jazzy-demo-nodes-py
  ros-jazzy-dummy-map-server ros-jazzy-dummy-robot-bringup ros-jazzy-dummy-sensors
  ros-jazzy-action-tutorials-cpp ros-jazzy-action-tutorials-interfaces ros-jazzy-action-tutorials-py
  ros-jazzy-examples-rclcpp-minimal-action-client ros-jazzy-examples-rclcpp-minimal-action-server
  ros-jazzy-examples-rclcpp-minimal-client ros-jazzy-examples-rclcpp-minimal-composition
  ros-jazzy-examples-rclcpp-minimal-publisher ros-jazzy-examples-rclcpp-minimal-service
  ros-jazzy-examples-rclcpp-minimal-subscriber ros-jazzy-examples-rclcpp-minimal-timer
  ros-jazzy-examples-rclcpp-multithreaded-executor ros-jazzy-examples-rclpy-executors
  ros-jazzy-examples-rclpy-minimal-action-client ros-jazzy-examples-rclpy-minimal-action-server
  ros-jazzy-examples-rclpy-minimal-client ros-jazzy-examples-rclpy-minimal-publisher
  ros-jazzy-examples-rclpy-minimal-service ros-jazzy-examples-rclpy-minimal-subscriber
)
sudo apt-get install -y "${PAQUETES[@]}"

# Que ningún autoremove futuro vuelva a quitarlos
sudo apt-mark manual $(dpkg-query -W -f='${Package}\n' 'ros-jazzy-*' 'python3.12*' 'libpython3.12*' 2>/dev/null) >/dev/null
echo "Marcados como manuales: ros-jazzy-*, python3.12*, libpython3.12*"

echo "=== Comprobación ==="
fallas=0
/usr/bin/python3.12 --version || fallas=1
"$HOME/ros_py312/bin/python" -c 'import sys; print("venv ros_py312:", sys.version.split()[0])' || fallas=1
bash -c 'source /opt/ros/jazzy/setup.bash && "$HOME/ros_py312/bin/python" -c "import rclpy; print(\"rclpy OK\")"' || fallas=1
bash -c 'source /opt/ros/jazzy/setup.bash && command -v ros2 >/dev/null && echo "ros2 CLI OK"' || fallas=1
/usr/bin/python3 -c 'import matplotlib, scipy, sympy; print("matplotlib/scipy/sympy OK (python3", __import__("sys").version.split()[0] + ")")' || fallas=1
if [[ $fallas == 0 ]]; then echo "REPARACIÓN COMPLETA"; else echo "HAY FALLAS: revisar la salida de arriba"; fi
