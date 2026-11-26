# __Advanced Ecosystem Integrations - MoveIt 2 (Jazzy)__

This technical manual details the baseline procedures for verifying low-level driver communications, configuring real-time DDS middle layers, and launching high-fidelity MoveIt 2 motion planning pipelines under ROS 2 Jazzy Jalisco.

## &sect; ROS 2 Driver Communication and Verification

<details>
<summary>👁️ Click to expand Driver Verification Steps (Skip if connection is already verified)</summary>

### Prerequisites
* **Environment Configuration:** Ensure your ROS 2 environment is properly configured (e.g., using the [Debian packages for ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debians.html)).
* **Workspace Readiness:** Verify that the Techman Robot (TM) ROS applications have compiled successfully in your workspace root directory.
* **TM Robot Preparation:** Confirm that the Techman Robot's operating software (**TMflow**) network interface parameters are configured and that the **Listen Node** task is actively running.

### Execution Steps
Open a terminal, navigate to your workspace directory (`<workspace>`), and source the setup script to make the environment visible to ROS 2:

```bash
source /opt/ros/jazzy/setup.bash
cd <workspace>
source ./install/setup.bash
```

Launch the communication driver to test and verify the live connection with the TM Robot:

```bash
ros2 run tm_driver tm_driver robot_ip:=<robot_ip_address>
```

*Example (Verifying a target robot located at static IP `192.168.10.2`):*
```bash
ros2 run tm_driver tm_driver robot_ip:=192.168.10.2
```

> 💡 **Developer Note:** You can open additional terminal tabs to run custom script nodes or standalone ROS commands. Remember to re-source the workspace environment (`source ./install/setup.bash`) whenever a new terminal window is spawned.
> 
> To safely shut down all execution routines, motion commands, and background driver networks, press **CTRL + C** across all active terminal windows.

</details>

---

## &sect; Usage with MoveIt 2 - Jazzy (Binary Installation)

### Installation
Install the core MoveIt 2 packages by referencing the official [MoveIt 2 Binary Tutorial](https://moveit.ros.org/install-moveit2/binary/):

```bash
sudo apt update
sudo apt install ros-jazzy-moveit
```

Install the required ROS 2 Jazzy control and visualization dependencies:

```bash
sudo apt install \
  ros-jazzy-controller-manager \
  ros-jazzy-joint-trajectory-controller \
  ros-jazzy-joint-state-broadcaster \
  ros-jazzy-moveit-ros-visualization \
  ros-jazzy-ros2-control \
  ros-jazzy-ros2-controllers
```

### DDS Configuration (Recommended)
For optimal performance with MoveIt 2, it is highly recommended to install and use **Cyclone DDS**:

```bash
sudo apt install ros-jazzy-rmw-cyclonedds-cpp
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
```

---

### Building the Workspace
Navigate to your specific workspace root directory (e.g., `~/tm2_ws`). If you are incorporating new application packages or building from scratch, it is recommended to flush the previous workspace cache directories:

```bash
# Sourcing and cleaning (Recommended for fresh builds)
source /opt/ros/jazzy/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
cd ~/tm2_ws
rm -rf build install log

# Workspace compilation
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
source ./install/setup.bash
```

---

## &sect; Launching MoveIt 2 Motion Planning

To spin up the comprehensive planning pipeline along with the graphical user interface, launch the dedicated configuration profile matching your target Xacro model token.

### 🔹 Command Syntax Template
```bash
ros2 launch <xacro_model_name>_moveit_config <xacro_model_name>_moveit.launch.py [robot_ip:=<ROBOT_IP_ADDRESS>]
```
> 💡 *Note: The `<xacro_model_name>` token defines your explicit hardware configuration footprint (e.g., `tm12s`, `tm12sx`, `tm12sft`, or `tm12sxft`). Cross-reference the official Support Model Matrix to ensure precise directory path resolution.*

### 🔹 Mode A: MoveIt 2 Offline Simulation Mode
To run the MoveIt 2 `MoveGroup` pipeline using a virtual arm model for offline trajectory validation, execute:

```bash
# Register workspace setup hooks and initialize the simulation tree (Example: TM12S Standard)
source ./install/setup.bash
ros2 launch tm12s_moveit_config tm12s_moveit.launch.py
```

### 🔹 Mode B: Real TM AI Cobot Hardware Control Mode
To send planned trajectories directly from MoveIt 2 to the real physical cobot hardware:

#### Prerequisites
1. Double-check that the hardware networking configurations on the robot control box are correctly set.
2. Confirm that the target **Listen Node** task is actively running inside **TMflow**.

```bash
# Register workspace setup hooks and launch live execution mapping (Example: TM12S Standard Hardware with IP 192.168.10.2)
source ./install/setup.bash
ros2 launch tm12s_moveit_config tm12s_moveit.launch.py robot_ip:=192.168.10.2
```

> ⚠️ **CAUTION:** This launch file will actuate the physical TM Cobot. If you are an entry-level operator or unfamiliar with the planned path trajectories, keep your hand on the physical **Robot Stick Stop Button** (Emergency Stop) at all times to intercept accidents immediately.

---

## 🛑 Safety Guidelines & Runtime Constraints

* ⚠️ **EMERGENCY READY CONSTRAINT:** Mode B commands physical arm manipulation. Entry-level operators or engineers unfamiliar with the planned trajectories **must** keep their hands resting on the physical **Hardware E-Stop / Robot Stick Stop Button** at all times to instantly terminate motion execution and intercept accidents immediately.
* 🚫 **HARDWARE NETWORKING REQUIREMENTS:** Before launching Mode B, double-check that the hardware networking boundaries on the robot control box are correctly mapped, and confirm that the target **Listen Node** task loop is actively polling inside **TMflow**.
* 🚫 **PROHIBITED CONCURRENCY:** **Running two TM ROS drivers simultaneously on the same IP address is strictly prohibited.** Since the `tm_driver` node is already integrated into the MoveIt launch files, do **NOT** execute `ros2 run tm_driver tm_driver ...` in parallel while using MoveIt 2 during Mode B operations.
* 🛑 **TEARDOWN & GRAPH DISPOSAL:** Once your application tests or manual motion routines are finished, issue a **CTRL + C** interrupt sequence across all active terminal shell frames to cleanly shut down background graph processes and clear network sockets.
