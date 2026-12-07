# RDKDC Lab 3

UR5e forward kinematics, body Jacobian and resolved-rate control (simulation).

## 1. Install ROS 2 Jazzy (Ubuntu 24.04)

```bash
sudo apt update && sudo apt install -y software-properties-common curl
sudo add-apt-repository universe
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null
sudo apt update
sudo apt install -y ros-jazzy-desktop ros-dev-tools ros-jazzy-ur-robot-driver ros-jazzy-tf-transformations
```

## 2. Build the course workspace

```bash
mkdir -p ~/rdkdc_ws/src
cd ~/rdkdc_ws/src
git clone https://github.com/Warrior-hound/rdkdc_jazzy.git rdkdc
cd ~/rdkdc_ws
source /opt/ros/jazzy/setup.bash
colcon build
echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc
echo "source ~/rdkdc_ws/install/local_setup.bash" >> ~/.bashrc
```

## 3. MATLAB

MATLAB with **ROS Toolbox** and **Robotics System Toolbox**.

## 4. Get this repo

```bash
cd ~
git clone https://github.com/chuhandanielzhang/rdkdclab3.git
```

## 5. Run

Terminal 1 (new terminal; run `conda deactivate` first if conda is active):

```bash
ros2 launch rdkdc ur5e_simulation.launch.py
```

Terminal 2:

```bash
matlab
```

In MATLAB:

```matlab
cd ~/rdkdclab3/Lab3_Code
lab3
```

## 6. Robot demo (Task 1, lab1_1)

Simulation first (TA check):

```bash
ros2 launch rdkdc ur5e_simulation.launch.py
```

```matlab
cd ~/rdkdclab3/Lab1_Code
lab1_1
```

Stop: `Ctrl+C` in terminal 1, `clear all` in MATLAB.

Real robot (pendant in Remote Control, e-stop ready):

```bash
ros2 launch rdkdc ur5e_interface.launch.py
# other IP: ros2 launch rdkdc ur5e_interface.launch.py robot_ip:=<ip>
# UR5: ros2 launch rdkdc ur5_interface.launch.py
```

```matlab
cd ~/rdkdclab3/Lab1_Code
lab1_1
```

Stop: `Ctrl+C` in terminal 1, `clear all` in MATLAB.

## Files

- `urFwdKin.m` - forward kinematics
- `urBodyJacobian.m` - body Jacobian
- `manipulability.m` - sigmamin, detjac, invcond
- `getXi.m` - twist from a homogeneous transform
- `urRRcontrol.m` - resolved-rate controller
- `lab3.m` - tests (a)-(e)
- `lab3_symbolic.m` - symbolic FK and Jacobian for the report
- `Lab1_Code/lab1_1.m` - joint moves for the robot demo
