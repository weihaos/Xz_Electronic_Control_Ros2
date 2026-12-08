# XZ ROS 2 MuJoCo 仿真框架

用 URDF 描述机器人和 ROS 2 控制接口，用 MJCF 描述 MuJoCo 物理模型。默认车型是带双 yaw 云台的四舵轮底盘，底盘和云台分别由独立的 ROS 2 控制器运行。

## 1. 环境要求与安装

### 1.1 准备系统和 apt 源

使用 **Ubuntu 22.04 Jammy、amd64、ROS 2 Humble、系统 Python 3.10**。C++ 控制器使用 C++17，通过 CMake 和 colcon 构建。显示 MuJoCo 窗口需要图形桌面和 OpenGL，服务器或自动化验收可用 `headless:=true`。

下面的命令都在 Bash 中执行。从源码工作区根目录开始，先确认当前目录有 `simulation.sh` 和 `src/`。

```bash
source /etc/os-release
printf '%s %s %s\n' "$ID" "$VERSION_CODENAME" "$(dpkg --print-architecture)"
locale charmap
```

预期第一行是 `ubuntu jammy amd64`，第二行是 `UTF-8`。需要时在当前终端运行 `export LANG=C.UTF-8`。环境不匹配时，先切换到符合要求的 Ubuntu 环境。

已配置 Ubuntu Universe 和 ROS 2 apt 源的机器可直接继续 1.2。全新系统先启用 Universe，再按 [ROS 2 Humble 官方 apt 源步骤](https://github.com/ros2/ros2_documentation/blob/humble/source/Installation/_Apt-Repositories.rst) 安装源配置包。

```bash
sudo apt update
sudo apt install -y ca-certificates curl software-properties-common
sudo add-apt-repository -y universe

ros_apt_version="$(curl -fsSL -o /dev/null -w '%{url_effective}' \
  https://github.com/ros-infrastructure/ros-apt-source/releases/latest)"
ros_apt_version="${ros_apt_version##*/}"
ros_apt_deb="$(mktemp /tmp/xz-ros2-apt-source.XXXXXXXX.deb)"
curl -fsSL -o "$ros_apt_deb" \
  "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ros_apt_version}/ros2-apt-source_${ros_apt_version}.jammy_all.deb"
sudo dpkg -i "$ros_apt_deb"
sudo apt update
```

### 1.2 安装基础系统包和锁定的仿真依赖

```bash
sudo apt update
sudo apt install -y build-essential cmake python3-colcon-common-extensions \
  python3-yaml python3-venv python3-distutils python3-numpy python3-pykdl \
  python3-lxml python3-tz python3-markupsafe graphviz liburdfdom-tools \
  libtinyxml2-dev libyaml-cpp-dev libfmt-dev libeigen3-dev libboost-dev \
  libgl1-mesa-dev libglu1-mesa-dev libegl1 libdw1 zlib1g-dev liblzma-dev \
  ros-humble-ros-base ros-humble-joy ros-humble-robot-state-publisher \
  ros-humble-yaml-cpp-vendor ros-humble-tinyxml2-vendor ros-humble-launch-testing-ros

test -r /opt/ros/humble/setup.bash
./scripts/setup_ros_deps.sh
source scripts/ros_env.bash
printf 'ROS_DISTRO=%s\n' "$ROS_DISTRO"
ros2 pkg prefix mujoco_ros2_control
```

预期 `ROS_DISTRO=humble`，插件路径位于工作区的 `.ros/humble/sysroot/opt/ros/humble`。安装脚本按 [依赖锁文件](scripts/ros-humble-jammy-amd64.lock) 中的版本、架构和 SHA-256 校验 42 个 `.deb`，解包到工作区。锁定范围包括 `ros2_control` 2.54.4、`joint_state_broadcaster` 2.54.1、`mujoco_ros2_control` 0.1.4 和 MuJoCo 3.12.0 的 vendor 包。

- apt 找不到锁定版本时，从已成功安装的机器复制 `.ros/humble/archives/` 到本机，在系统基础包已安装的前提下运行 `./scripts/setup_ros_deps.sh --archives /path/to/archives`。实际归档须通过同一份锁校验。
- 脚本提示已有 `.ros/humble` 与锁不匹配时，把旧目录移到一个备用路径后重新运行。用 `cmp scripts/ros-humble-jammy-amd64.lock .ros/humble/packages.lock` 可以检查已安装的锁。
- `XZ_ROS_SETUP=/path/to/setup.bash` 可选择其他完整 Humble 环境。指定后 `ros_env.bash` 会直接使用该环境提供的仿真依赖。
- ROS 和 colcon 在系统 Bash 环境中运行。`pyproject.toml` 的 Python ≥3.13 声明属于独立的 Python 项目元数据，导入模型用的 Viewer 虚拟环境也单独准备。

### 1.3 构建项目、启动默认车型并验收

在工作区根目录构建两个项目包。源码位置或 ROS 环境变更后，在构建命令末尾加 `--cmake-clean-cache`。

```bash
source scripts/ros_env.bash
colcon build --base-paths src/xz_mujoco_bringup src/swerve_effort_controller \
  --symlink-install
source install/local_setup.bash
ros2 pkg prefix xz_mujoco_bringup
ros2 pkg prefix swerve_effort_controller
./simulation.sh --show-args
```

构建应结束于 `2 packages finished`，两个项目包的前缀应在当前工作区的 `install/` 下。启动仿真时脚本会加载系统 ROS、锁定依赖和本地构建结果。

```bash
./simulation.sh headless:=true start_joy:=false
```

保持仿真运行，另开一个位于工作区根目录的 Bash 终端检查。

```bash
source scripts/ros_env.bash
source install/local_setup.bash
ros2 control list_controllers
ros2 control list_hardware_interfaces
ros2 topic echo /joint_states --once
```

- `joint_state_broadcaster`、`swerve_effort`、`dual_yaw` 应为 `active`。
- 默认底盘占用 8 路力矩命令，双 yaw 占用 2 路，对应命令接口显示 `[claimed]`。`pitch_joint/effort` 已导出，默认显示 `[unclaimed]`，加载 Pitch 控制器后才会被领取。
- `/joint_states` 应有 13 个关节，可在 `name`、`position`、`velocity` 数组中按同一索引核对反馈。主动 Pitch 和两条从动关节都应出现。

验收通过后可运行 `./simulation.sh` 打开 GUI 并启动手柄，或用 `./simulation.sh start_joy:=false` 配合另一个终端的 `ros2 run swerve_effort_controller swerve_keyboard`。键盘 `1/2` 调 `vx`，`3/4` 调 `vy`，`5/6` 调角速度，`7/8` 调云台航向偏角，各键按一次累加或累减，`0` 清零底盘速度。手柄编号用 `device_id:=0` 选择。`start_joy:=false` 关闭 SDL 驱动，车型配置了手柄文件时，映射节点仍可接收外部 `/joy`。

## 2. 文件职责

### 2.1 启动、构建与现成配置

| 文件 | 职责 |
| --- | --- |
| [simulation.sh](simulation.sh) | 日常启动入口。加载环境并转发 `robot_config`、`headless`、`start_joy`、`device_id`。 |
| [scripts/setup_ros_deps.sh](scripts/setup_ros_deps.sh) | 下载或复用归档，校验和解包锁定依赖。 |
| [scripts/ros_env.bash](scripts/ros_env.bash) | 供构建和启动共用的 ROS 环境入口。 |
| [scripts/ros-humble-jammy-amd64.lock](scripts/ros-humble-jammy-amd64.lock) | 记录补充依赖的包版本、架构和 SHA-256。 |
| [swerve_effort_controller/launch/simulation.launch.py](src/swerve_effort_controller/launch/simulation.launch.py) | 读取车型清单，校验路径和控制器实例，将统一的 yaw 标定和电机参数传给控制器，按车型启动输入节点。默认车型在这里选择。 |
| [xz_mujoco_bringup/launch/sim.launch.py](src/xz_mujoco_bringup/launch/sim.launch.py) | 展开 URDF/Xacro，设置 MuJoCo 模型路径和窗口模式，启动 `robot_state_publisher`、仿真节点及控制器 spawner。 |
| [xz_mujoco_bringup/config/](src/xz_mujoco_bringup/config) | 差速、麦轮、Ackermann、机械臂和夹爪的通用示例参数。 |
| [arm.urdf](src/xz_mujoco_bringup/description/arm.urdf)、[arm.xml](src/xz_mujoco_bringup/description/arm.xml) | 自带的双关节机械臂，用于示范以位置接口驱动轨迹控制器。 |
| [xz_mujoco_bringup 的 CMakeLists.txt](src/xz_mujoco_bringup/CMakeLists.txt) 和 [package.xml](src/xz_mujoco_bringup/package.xml) | 安装 `config/`、`description/`、`launch/`，声明 ROS 包及运行依赖。 |
| [控制器包的 CMakeLists.txt](src/swerve_effort_controller/CMakeLists.txt)、[package.xml](src/swerve_effort_controller/package.xml)、[插件注册 XML](src/swerve_effort_controller/swerve_effort_controller.xml) | 声明依赖，构建 C++ 控制器共享库和键盘、手柄节点，注册底盘与双 yaw 插件类。 |
| [操作图解 PDF](docs/URDF-MuJoCo-闭链与关节反馈图解.pdf) | MeshLab 减面、Viewer 导出、Pitch 闭链和关节反馈的截图流程。 |

`build/`、`install/`、`log/` 和 `.ros/humble/` 由构建或安装生成。修改模型和程序时从 `src/` 里的原文件入手。

### 2.2 默认车型的模型与参数

车型示例在 [swerve_vehicle_description/](src/xz_mujoco_bringup/description/swerve_vehicle_description)。按 `-----------------------------------Custom--------------------` 可以查找源码和配置中的自定义入口。

| 文件 | 职责与换车型时需要核对的参数 |
| --- | --- |
| [robot.yaml](src/xz_mujoco_bringup/description/swerve_vehicle_description/robot.yaml) | 车型清单。指定 URDF、MJCF、控制器配置和实例列表，以及选用的电机、手柄文件。大小 yaw 的关节名、方向、零位在 `yaw_calibration` 统一维护。 |
| [urdf/swerve_vehicle.urdf](src/xz_mujoco_bringup/description/swerve_vehicle_description/urdf/swerve_vehicle.urdf) | 机器人树、关节轴、网格，以及 `ros2_control` 的命令和状态接口。 |
| [MJCF/mjmodel.xml](src/xz_mujoco_bringup/description/swerve_vehicle_description/MJCF/mjmodel.xml) | 仿真的浮动基座、惯量、地面、接触、关节限位、Pitch 闭链、执行器。 |
| [meshes/](src/xz_mujoco_bringup/description/swerve_vehicle_description/meshes) | URDF 和 MJCF 引用的视觉与碰撞网格。 |
| [config/controllers.yaml](src/xz_mujoco_bringup/description/swerve_vehicle_description/config/controllers.yaml) | 控制器类型、关节名、舵轮几何、标定、跟随和双 yaw PID。`update_rate: 100` 是控制器管理器的目标更新频率，单位 Hz。 |
| [config/actuators.yaml](src/xz_mujoco_bringup/description/swerve_vehicle_description/config/actuators.yaml) | 控制器端的电机参数。转向 GM6020 使用位置、速度两环，驱动 M3508 使用速度环。这里设 PID 和输出力矩上限，仿真的传动比与执行器输入限幅在 MJCF 中设置。 |
| [config/gamepad.yaml](src/xz_mujoco_bringup/description/swerve_vehicle_description/config/gamepad.yaml) | 手柄轴、按键、方向、速度上限与所发话题。 |
| [config/joint_axes_left_hand.json](src/xz_mujoco_bringup/description/swerve_vehicle_description/config/joint_axes_left_hand.json)、[config/pitch_closure.json](src/xz_mujoco_bringup/description/swerve_vehicle_description/config/pitch_closure.json) | 轴系和闭链几何的设计记录。实际生效的参数写在 URDF、MJCF 和车型 YAML 中。 |
| 车型目录下的 `CMakeLists.txt` 和 `package.xml` | CAD 导出时保留的 catkin 元数据。当前 ROS 2 入口由外层 `xz_mujoco_bringup` 安装模型目录。 |

### 2.3 控制代码从哪里读和改

| 文件 | 职责 |
| --- | --- |
| [task/chassis_task/swerve_chassis_controller.cpp](src/swerve_effort_controller/src/task/chassis_task/swerve_chassis_controller.cpp) | 底盘 `update()` 读取关节反馈，处理速度、跟随与自旋指令，调用舵轮解算和 PID，写入四组转向、驱动力矩。 |
| [task/gimbal_task/dual_yaw_controller.cpp](src/swerve_effort_controller/src/task/gimbal_task/dual_yaw_controller.cpp) | 云台 `update()` 读取大小 yaw 和浮动基座反馈，调用双 yaw 算法，写入两路力矩。 |
| [algorithm/](src/swerve_effort_controller/src/algorithm) | `pid.*` 实现 PID，`swerve_kinematics.*` 做舵轮运动学，`dual_yaw_control.*` 计算双 yaw 目标。头文件声明接口，`.cpp` 实现运算。 |
| [bsp/swerve_keyboard.cpp](src/swerve_effort_controller/src/bsp/swerve_keyboard.cpp)、[bsp/swerve_gamepad.cpp](src/swerve_effort_controller/src/bsp/swerve_gamepad.cpp) | 把键盘或手柄输入转成 ROS 话题指令，供控制任务接收。 |
| [mujoco_ros2_control_node.cpp](src/upstream/mujoco_ros2_control/mujoco_ros2_control/src/mujoco_ros2_control_node.cpp#L163) | 当前仿真使用的 `cm->read()`、`cm->update()`、`cm->write()` 调用入口。 |
| [mujoco_system_interface.cpp](src/upstream/mujoco_ros2_control/mujoco_ros2_control/src/mujoco_system_interface.cpp) | 软件关节接口和 MuJoCo 数据的转换。位置、速度从 `qpos/qvel` 读出，控制器写的力矩命令在硬件 `write()` 中送到 `ctrl`。 |

底盘和云台控制任务放在各自的 `task/` 目录，数值算法放在 `algorithm/`，输入设备接入放在 `bsp/`。要接入自写算法，在所选控制器的 `update()` 读取 `state_interfaces_`，用本次 `period` 计算，再通过 `command_interfaces_` 写入力矩。新增算法源文件要加入控制器包的 CMake 目标。新增控制器类还要导出 pluginlib 类、登记插件 XML，并在车型 YAML 选中对应实例。

## 3. 用自己的 URDF 接入新车型

### 3.1 复制车型目录，核对 URDF 和网格

在工程根目录运行。示例把新车型命名为 `new_robot`，把下方的源文件路径改成你的实际文件。

```bash
description="$PWD/src/xz_mujoco_bringup/description"
robot="$description/new_robot"
test ! -e "$robot" && cp -a "$description/swerve_vehicle_description" "$robot"
cp -- /path/to/my_robot.urdf "$robot/urdf/my_robot.urdf"
check_urdf "$robot/urdf/my_robot.urdf"
```

如果原模型是 Xacro，先加载 `source scripts/ros_env.bash`，再用 `xacro /path/to/my_robot.urdf.xacro > "$robot/urdf/my_robot.urdf"` 生成导入用 URDF。把所有引用的视觉、碰撞网格和纹理放进新车型，逐个检查路径和大小写。供 MuJoCo 导入的 URDF 使用可直接解析的网格路径，例如 `../meshes/base_link.STL`。ROS 的 `package://` 地址可在导入用副本中换为对应的相对文件路径。

用 [Robot Viewer](https://viewer.robotsfan.com/) 拖入可提供给该站点的 URDF 和所需网格，检查基座朝向、各关节转轴和正方向。项目的车体约定是左手 `X` 前、`Y` 右、`Z` 上。URDF/MJCF 的旋转仍按其自身坐标与旋转规则解释，按实际模型调整轴方向和控制器的符号参数。几何过密时用 MeshLab 给碰撞面另存简化 STL，并核对外廓和接触面，保留原视觉网格、惯量和安装位姿。参考[图解第 2–3 页](docs/URDF-MuJoCo-闭链与关节反馈图解.pdf#page=2)。

### 3.2 导出 MJCF 并补物理配置

锁定依赖自带 MuJoCo 的 `compile` 工具。用它将 URDF 导出到 `MJCF/imported.xml`，再加载一次验证网格路径。

```bash
source scripts/ros_env.bash
mujoco_compile="$(ros2 pkg prefix mujoco_vendor)/opt/mujoco_vendor/bin/compile"
"$mujoco_compile" "$robot/urdf/my_robot.urdf" "$robot/MJCF/imported.xml"
"$mujoco_compile" "$robot/MJCF/imported.xml"
```

`compile` 输出 `Done` 表示模型已可加载。导出流程也可用 Python Viewer 完成。有图形桌面时，在单独的虚拟环境安装 `mujoco==3.12.0`，从临时导出目录启动 Viewer。

```bash
viewer_env="${XDG_CACHE_HOME:-$HOME/.cache}/xz-mujoco-viewer-3.12.0"
python3 -m venv "$viewer_env"
"$viewer_env/bin/python" -m pip install 'mujoco==3.12.0'
viewer_output="$(mktemp -d)"
(cd "$viewer_output" && "$viewer_env/bin/python" -m mujoco.viewer \
  --mjcf="$robot/urdf/my_robot.urdf")
```

点 **Pause → File → Save xml**，关闭 Viewer 后运行 `realpath "$viewer_output/mjmodel.xml"` 确认输出，再把它复制为新车型的 `MJCF/imported.xml`。参考[图解第 4 页](docs/URDF-MuJoCo-闭链与关节反馈图解.pdf#page=4)。

在导出文件上按车型补全以下内容，改一组就重新加载一次。

1. **底座、接触和限位**。移动底盘在顶层车体加入 `<freejoint/>`，设置初始离地高度，加入地面并检查轮胎接触。用 `<contact><exclude …/></contact>` 对相邻机构做局部排除时，确保车轮与地面仍可接触。检查惯量、关节轴和单位。当前 MJCF 写了 `<compiler angle="radian"/>`，±30° 对应 `range="-0.5235987756 0.5235987756"`。
2. **执行器**。以 `<actuator><motor name="…" joint="…" gear="1" ctrllimited="true" ctrlrange="…" /></actuator>` 为力矩接口示例。每个主动关节登记自己的 motor，`joint` 必须匹配模型。核对 `gear` 和 `ctrlrange` 与控制器的关节侧力矩限幅。
3. **机械闭链**。按各自 body 的局部坐标放置两个闭合点 `site`，再在 `<equality>` 里用 `<connect site1="…" site2="…"/>` 连接。参考当前模型的 Pitch 平行铰链和 [图解第 5–6 页](docs/URDF-MuJoCo-闭链与关节反馈图解.pdf#page=5)。从动关节由机构约束驱动，只导出状态。如果旧 URDF 用 `mimic` 近似同一闭链，接入真实闭链反馈时去掉对应从动关节的 `mimic`。
4. **选配 IMU**。在实际安装的 body 内加 `<site>`。`pos` 为相对该 body 的位置（米），`quat` 为相对安装四元数（`w x y z`）。例如挂在 `small_yaw_link` 下的 `pos="0 0 0" quat="1 0 0 0"` 表示挂在该局部原点并沿用它的坐标轴。然后在 MJCF 的 `<sensor>` 为同一个 site 加 `framequat`、`gyro`、`accelerometer`，用同一名前缀和 `_quat`、`_gyro`、`_accel` 后缀。ROS 侧还需在 URDF 的 `ros2_control` 登记 `mujoco_type=imu`、`mujoco_sensor_name` 前缀和相应的 10 个状态分量。如需 `sensor_msgs/Imu` 话题，另装 `ros-humble-imu-sensor-broadcaster` 并在车型控制器中配置，URDF 的传感器 TF 应与 site 位姿对齐。

### 3.3 在 URDF 声明接口

在根节点 `<robot>` 内增加或更新 `<ros2_control>`。以下是一条主动关节的最小示例，把名称换成你自己的 URDF 和 MJCF 中已有的关节名。

```xml
<ros2_control name="NewRobotMujoco" type="system">
  <hardware>
    <plugin>mujoco_ros2_control/MujocoSystemInterface</plugin>
  </hardware>

  <joint name="front_left_steering_joint">
    <command_interface name="effort"/>
    <state_interface name="position"/>
    <state_interface name="velocity"/>
  </joint>
</ros2_control>
```

每个主动关节要核对 **URDF 的关节和接口名称、MJCF 的关节和 actuator 绑定、控制器 YAML 中的关节名**。从动或仅需观测的关节只声明 `state_interface`。浮动基座按自由关节处理，留给仿真发布浮动基座状态。复用通用位置或速度控制器时按所选控制器提供匹配的命令、状态与 MJCF 执行器类型。

### 3.4 填车型 YAML，分阶段启动

先把新车型 `robot.yaml` 里的路径换成实际导入的文件。相对路径始终从清单所在目录解析，`controllers` 使用 `controller_manager.ros__parameters` 中声明的**实例名**。

```yaml
urdf: urdf/my_robot.urdf
mjcf: MJCF/imported.xml
controller_config: config/controllers.yaml
controllers: [joint_state_broadcaster]
```

1. 先只选 `joint_state_broadcaster`，并保留 `controllers.yaml` 中它的 `type`。验证模型加载、状态话题和关节名。
2. 再把 `controllers` 改为 `[swerve_effort]`，按新模型在 `config/controllers.yaml` 填四组舵轮。核对转向/驱动关节名、基座下的 `x/y`（米）、车轮半径 `wheel_radius`（米）、两轴符号、转向零偏（弧度）。在清单加 `actuator_config: config/actuators.yaml`，使记载的电机型号与各模块引用一致。仅有底盘时设 `translation_frame: chassis`、`yaw_follow.enabled: false`。底层启动器仍会加载关节状态广播器。
3. 有双 yaw 时才加 `dual_yaw`。把两关节的 `joint`、`sign`（±1）、`zero`（机械零位处的原始关节读数，弧度）写入 `robot.yaml` 的 `yaw_calibration`，并删除 `controllers.yaml` 中的同名重复标定。根据车型选择平移参考系、随动参数和云台 PID。需要手柄时，在清单加 `gamepad_config: config/gamepad.yaml` 并核对各控制器实例话题。
4. 四舵轮算法使用四组转向/驱动关节。其他机构可选择下节的通用预设，或实现并注册自己的控制器插件。

每次切换阶段，先停止上一轮仿真，再从工程根目录启动新清单，复用 1.3 的验收命令。

```bash
./simulation.sh robot_config:="$robot/robot.yaml" headless:=true start_joy:=false
```

`robot_config` 使用源码车型的绝对路径时，URDF、MJCF 和 YAML 可以在下一次启动直接读取。要更改默认车型时，再修改 `simulation.launch.py` 中的 `default_profile` 并重新构建。适配期间先用低速命令验证单方向的运动与反馈，确认关节方向、接口领取后再提高速度。

## 4. 通用控制器预设与机械臂例程

| `profile` | 预设 | 所需接口 |
| --- | --- | --- |
| `diff_drive` | `diff_drive_controller` | 左右轮速度命令和反馈。 |
| `mecanum` | `mecanum_drive_controller` | 四轮速度命令和反馈，侧移还取决于轮组接触模型。 |
| `ackermann` | `ackermann_steering_controller` | 转向位置命令、反馈和驱动轮速度命令、反馈。 |
| `arm` | `joint_trajectory_controller` | 多关节位置命令及位置、速度反馈。 |
| `gripper` | `gripper_controllers` | 主动关节位置命令及位置、速度反馈。 |

选择通用预设时按需安装相应包。这些控制器独立于默认舵轮车型的依赖锁，机械臂示例只需其中的轨迹控制器。

```bash
sudo apt install -y ros-humble-joint-trajectory-controller
source scripts/ros_env.bash
source install/local_setup.bash
ros2 launch xz_mujoco_bringup sim.launch.py headless:=true
```

在另一个加载了相同环境的终端发送轨迹，检查 `joint1`、`joint2` 的反馈。

```bash
ros2 action send_goal /arm_controller/follow_joint_trajectory \
  control_msgs/action/FollowJointTrajectory \
  '{trajectory: {joint_names: [joint1, joint2], points: [{positions: [0.4, -0.5], time_from_start: {sec: 2}}]}}'
ros2 topic echo /joint_states --once
```

使用自己的车型走通用入口时，安装所选预设对应的 apt 包，并同时显式传 URDF、MJCF 和控制器 YAML。

```bash
ros2 launch xz_mujoco_bringup sim.launch.py profile:=mecanum \
  robot_urdf:=/path/to/robot.urdf mujoco_model:=/path/to/scene.xml \
  controller_config:=/path/to/controllers.yaml
```

同一份 YAML 可声明多个控制器，用 `controllers:=arm_controller,gripper_controller` 指定要启动的实例。通用入口也会加载 `joint_state_broadcaster`。

## 5. 上游源码

[src/upstream/](src/upstream) 保留控制框架和插件源码及原许可证，适合追踪仿真回路。标准安装使用 1.2 的二进制锁和 1.3 的项目构建命令。

| 本地目录 | 内容 | 上游版本 |
| --- | --- | --- |
| [ros2_control](src/upstream/ros2_control) | 控制器管理、硬件接口和资源管理 | [2.54.4](https://github.com/ros-controls/ros2_control/tree/7f26da889aa0898442d1c0a135ae001add1a9878) |
| [ros2_controllers](src/upstream/ros2_controllers) | 通用控制器和状态广播器 | [2.54.1](https://github.com/ros-controls/ros2_controllers/tree/65db73628ebac1948833f0fbdc60973c74d6cd0e) |
| [mujoco_ros2_control](src/upstream/mujoco_ros2_control) | MuJoCo 硬件插件、仿真节点和消息定义 | [0.1.4](https://github.com/ros-controls/mujoco_ros2_control/tree/3067827c09ca9eeefd33b960a127d46599466752) |

确实需要修改上游时，另建独立构建目录，在准备好对应的 Humble 编译依赖后关闭上游测试构建精简源码集合。

```bash
source scripts/ros_env.bash
colcon --log-base log/upstream build --base-paths src \
  --build-base build/upstream --install-base install/upstream \
  --packages-up-to xz_mujoco_bringup --cmake-args -DBUILD_TESTING=OFF
```
