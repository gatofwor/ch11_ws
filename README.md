# 第 11 章实验工作空间

配套教材见 Chapter 11。建议先读 11.2，完成安装、离线检查与编译。系统目标为 Ubuntu 22.04、ROS 2 Humble、Gazebo Fortress 和 MoveIt 2。此包不含 ROS 安装程序。

## 启动顺序

每个 Bash 终端都要加载环境。请先将 ch11_ws 文件夹复制到主目录，域号请选独立实验域。

```bash
source /opt/ros/humble/setup.bash
cd ~/ch11_ws
# 首次使用请先按教材 11.2 安装依赖
python3 tools/check.py
colcon build --symlink-install
source install/setup.bash
export ROS_DOMAIN_ID=41
export IGN_PARTITION=ch11_41
```

下列四种模式只开一种，切换时先退出上一组进程。另一个终端只需加载 ROS 和工作空间环境并设置相同的域号与分区。先检查 `ros2 control list_controllers`、`/clock` 和 `/joint_states`，再操作。

| 实验 | 终端 A | 终端 B |
|---|---|---|
| 空场控制 | `ros2 launch my_arm_description gazebo.launch.py` | `ros2 run my_arm_examples arm_trajectory_client.py` |
| 空场规划 | `ros2 launch my_arm_moveit_config simulation.launch.py` | `ros2 launch my_arm_examples demo.launch.py target:=xyz` |
| 挡板检查 | `ros2 launch my_arm_moveit_config simulation.launch.py board:=true` | `ros2 run my_arm_examples check_board.py` |
| 空载夹爪 | `ros2 launch my_arm_moveit_config simulation.launch.py gripper:=true` | `ros2 run my_arm_examples fingers.py` |

C++ 客户端默认只规划。挡板场景的执行次序见教材 11.5.3。Python 轨迹与手指脚本会直接发送命令，不具备避障能力。仅限独立仿真，禁止接入真实机械臂。

工作空间仅打包源码，不携带 build、install、log 目录。各包的维护者邮箱是教学占位值，发布到个人仓库前可自行替换。MIT 许可适用于本包新编写的示例源码，教材正文另计。

无窗口联合仿真可追加 `server_only:=true rviz:=false`。详见

## Revised lab and captures

On the existing virtual machine, run `source ~/ch11_ws/env.sh` in each terminal.
On a fresh Humble installation, install the dependencies from section 11.2
before building. The source archive contains no binaries or dependency overlay.

The current run is documented in Lab11-Revised-Report.md and
Lab11-Revised-Evidence.txt, distributed with the screenshots.

Use the measurement and optional path display tools from the workspace root
after sourcing the built environment:

```bash
python3 tools/control_state.py
python3 tools/measure.py right /tmp/ch11-right.json --expected 0.370530 -0.381511 0.218872
PYTHONPATH="$PWD/src/my_arm_examples/scripts:${PYTHONPATH:-}" python3 tools/trace_path.py /tmp/ch11-paths.jsonl
```
