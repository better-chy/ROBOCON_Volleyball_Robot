# ROBOCON 排球机器人（排球二车）

这是我为全国大学生机器人大赛 ROBOCON（沙排之王）做的一台接球、击球机器人，下面是它的 ROS2 控制工程。机器人底盘用四个全向轮，可以向任意方向平移，用 Xbox 手柄遥控；车上有一块可以调角度的接球板，还有一套击球机构，按一下按钮就能把球打出去。

## 比赛成绩

获得全国大学生机器人大赛 ROBOCON 二等奖：[个人奖状](https://github.com/user-attachments/files/33045287/_._.pdf) · [队伍奖状](https://github.com/user-attachments/files/34113990/_._.pdf)

<img width="480" alt="robot_compressed" src="https://github.com/user-attachments/assets/f3f91c08-7e41-4bc2-a0fd-208b7810dd06" />

## 能做什么

- **手柄开车**：左摇杆控制前后左右平移，右摇杆控制转向，四个轮子的速度由程序自动算出来。
- **调接球板角度**：用手柄扳机键抬起或放下接球板，角度有上下限，不会转过头。
- **一键击球**：按下手柄 A 键，或者红外传感器检测到球，三个电机一起动作把球击出，击完自动回到准备位置，并有冷却时间，防止连按。
- **一条命令启动**：整车所有节点用一个 launch 文件一起拉起来。

## 安全和稳定性

车上用的是大功率轮毂电机，失控会很危险，所以我在软件里加了几层保护：

- **速度限幅**：轮速和电机速度都有上限，手柄推到底也不会超过。
- **加减速限制**：启动和刹车的加速度是限定的，刹车比启动更温和，车不会突然窜出去或急停到打滑。
- **通信超时保护**：电机驱动节点 800 毫秒收不到新的速度指令，就自动停车。
- **击球防连发**：击球后有 400 毫秒的锁定时间。
- **位置限位**：接球板和击球电机的目标位置都被限制在安全范围内。

## 硬件组成

| 部件 | 说明 |
| --- | --- |
| 主控 | 地平线 RDK X5 |
| 底盘电机 | 4 个达妙 DM-H6215 轮毂电机，搭配全向轮 |
| 接球板电机 | 1 个达妙 DM-J4310，调整接球板俯仰角度 |
| 击球电机 | 3 个达妙 DM-J4310，共同完成击球动作 |
| 遥控 | Xbox 手柄 |
| 通信 | CAN 总线（SocketCAN，`can0`，1 Mbps） |

## 软件环境

Ubuntu、ROS2 Humble、C++、SocketCAN。

## 系统是怎么工作的

手柄的操作先变成速度指令，再算成四个轮子各自的转速，最后通过 CAN 总线发给电机：

```mermaid
flowchart LR
    JOY["Xbox 手柄"] --> J["/joy"]
    J --> T["teleop_twist_joy"] --> CV["/cmd_vel"]
    CV --> BC["base_controller<br/>全向轮运动学解算"] --> WS["/wheel_speeds"]
    WS --> DRV["dm_motor_node"]
    J --> PC["pitch_controller"] --> PT["/pitch_target_rad"] --> DP["dm_pitch_motor_node"]
    J --> HT["joy_hit_trigger_node"] --> HIT["/hit_trigger"]
    IR["红外传感器"] --> IT["infrared_trigger_node"] --> HIT
    HIT --> DH["dm_hit_motor_node"]
    DRV --> CAN["CAN 总线 · can0"]
    DP --> CAN
    DH --> CAN
    CAN --> M["达妙电机"]
```

底盘上四个全向轮按 45° 方向安装，从上往下看，车头朝前时：

| 轮子 | 位置 | 电机 ID |
| --- | --- | --- |
| 轮 2 | 左前 | 2 |
| 轮 3 | 右前 | 3 |
| 轮 1 | 左后 | 1 |
| 轮 4 | 右后 | 4 |

车体坐标系：+x 向前，+y 向左，逆时针转为正。

## 工程结构

代码放在 [排球二车/ros2_code/src](排球二车/ros2_code/src)，一共六个功能包，各管一块：

| 功能包 | 作用 |
| --- | --- |
| `dm_msgs` | 自定义消息 |
| `base_controller` | 把 `/cmd_vel` 速度指令解算成四个轮子的转速 |
| `vobot_dm_driver` | 通过 CAN 总线驱动达妙电机，包括底盘、接球板和击球三组 |
| `pitch_controller` | 根据手柄扳机键计算接球板的目标角度 |
| `hit_controller` | 处理击球触发，支持手柄 A 键和红外传感器两种方式 |
| `robot_bringup` | 一键启动整车 |

## 怎么跑起来

**1. 打开 CAN**

```bash
sudo ip link set can0 down
sudo ip link set can0 up type can bitrate 1000000 restart-ms 100
ip -details link show can0
```

**2. 编译**

```bash
cd ~/ros2_vo_ws
source /opt/ros/humble/setup.bash
colcon build
source install/setup.bash
```

**3. 启动整车**

```bash
ros2 launch robot_bringup full_stack.launch.py
```

## 调试时常用的命令

```bash
ros2 topic list                    # 看有哪些话题
ros2 topic echo /joy               # 手柄原始数据
ros2 topic echo /cmd_vel           # 速度指令
ros2 topic echo /wheel_speeds      # 四个轮子的目标速度

# 不用手柄，手动触发一次击球
ros2 topic pub --once /hit_trigger std_msgs/msg/Bool "{data: true}"
```

## 现在做到哪一步了

已经能实际运行：

- 手柄遥控底盘平移和转向
- 通过 CAN 总线控制四个底盘电机
- 手柄控制接球板俯仰
- 手柄按钮触发击球
- 红外传感器检测到球后自动触发击球

## 其他资料

- [比赛规则 PDF](2026年第二十五届全国大学生机器人大赛ROBOCON沙排之王比赛规则V1.0.pdf)
- `中期检查图片` 文件夹里是中期检查时的照片、视频片段和回执。
- 下位机 STM32 代码在子模块 `STM32`，对应我的仓库 [VolleyballRobot](https://github.com/better-chy/VolleyballRobot)。
