# AGENTS.md — nero_vr_teleop

> 本文件为 Kimi Code CLI / AI Agent 提供项目上下文。  
> 项目路径：`/home/chamber/agx_arm_ws/src/nero_vr_teleop`

---

## 1. 项目概述

`nero_vr_teleop` 是一个 ROS2 (Jazzy) Python 包，用于通过 **Meta Quest 3 VR 手柄** 遥操作 **Nero 7-DOF 机械臂**。

- 控制方式：VR 手柄位姿通过 UDP 发送到 PC，PC 端将手柄运动映射为机械臂末端目标位姿，再发给下位机控制器 `agx_arm_ctrl`。
- 末端控制接口：
  - `/control/move_p` (`geometry_msgs/PoseStamped`)：笛卡尔空间目标点
  - `/control/move_js` (`sensor_msgs/JointState`)：关节空间目标点
- 反馈接口：
  - `/feedback/tcp_pose` (`geometry_msgs/PoseStamped`)
  - `/feedback/joint_states` (`sensor_msgs/JointState`)

---

## 2. 关键文件与结构

```
nero_vr_teleop/
├── launch/vr_teleop.launch.py      # 启动文件，所有可调参数入口
├── nero_vr_teleop/
│   ├── nero_controller.py          # ROS2 适配器：订阅反馈、发布 move_p / move_js
│   ├── nero_operator.py            # 核心遥操作循环：UDP 接收 → 坐标映射 → 目标生成
│   ├── dual_teleop.py              # ROS2 节点：创建 1~2 个 NeroArmOperator 线程 + 统一 button UDP 监听
│   ├── nero_ik_pink.py             # 7-DOF IK：Pinocchio + Pink 差分 IK
│   ├── nero_ik.py                  # 旧版 IK（备用，当前未使用）
│   ├── calibration_helper.py       # 无 Quest 时的校准辅助脚本
│   ├── calibrate_vr.py             # 有 Quest 时的交互式校准脚本
│   ├── quest_parser.py             # 解析 Quest UDP 包（pose / button / event）
│   ├── filter.py                   # 低通滤波器（增量模式下已弃用）
│   ├── vr_connection_test.py       # UDP 连接测试工具
│   └── test_receiver.py            # 纯 Python UDP 接收测试
├── openteach_core/                 # 历史遗留工具包，当前主要用 Component/Timer
├── package.xml
└── setup.py
```

### 2.1 运行入口

```bash
# 默认单臂（右手）笛卡尔控制
ros2 launch nero_vr_teleop vr_teleop.launch.py

# 使用 IK（关节空间）
ros2 launch nero_vr_teleop vr_teleop.launch.py use_ik:=true

# 双手
ros2 launch nero_vr_teleop vr_teleop.launch.py enable_left:=true
```

### 2.2 关键参数（launch 中可覆盖）

| 参数 | 默认值 | 含义 |
|------|--------|------|
| `quest_ip` | `10.157.71.173` | Quest 3 IP（仅日志参考，实际监听 `0.0.0.0`） |
| `right_hand_port` | `8087` | 右手 pose UDP 端口 |
| `left_hand_port` | `8110` | 左手 pose UDP 端口 |
| `button_port` | `8095` | 按钮/事件 UDP 端口（双手共享） |
| `pos_scale` | `0.3` | 位置缩放（手柄 delta → 机械臂 delta） |
| `rot_scale` | `1.0` | 旋转缩放 |
| `max_step_pos` | `0.10` | 单帧笛卡尔位置上限（m） |
| `use_ik` | `false` | 是否通过 IK 生成关节目标 |
| `enable_pose_following` | `true` | IK 时是否跟踪姿态 |
| `soft_hand_enabled` | `true` | 是否启用软体手（仅 `soft_hand_side` 匹配侧生效） |
| `soft_hand_hand_id` | `-1` | 软手 ID（`-1`=自动按 side 推断：right=1, left=0） |
| `soft_hand_side` | `right` | 哪一侧 VR operator 驱动软手；启用双手时自动变为 `both` |
| `soft_hand_cmd_topic` | `control/soft_hand_cmd` | 软手命令 topic |
| `soft_hand_deflate_servos` | `[30, 30]` | B 键放气后舵机回归角度（launch 中需写成 `[30, 30]` 数组格式） |

---

## 3. 构建命令

```bash
cd /home/chamber/agx_arm_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select nero_vr_teleop --symlink-install
source install/setup.bash
```

---

## 4. 当前已知问题与决策记录

### 4.1 遥操作卡顿问题（已定位）

- **根本原因：Quest → PC 的 UDP 丢包**，非代码或 IK 问题。
- 证据：在 `nero_operator.py` 中加入诊断期间，`DIAG` 日志显示 `no_data=12~40/120`，即 10%~33% 帧未收到 UDP 包。
- **当前策略**：用户决定先自行解决网络问题，代码已恢复到卡顿讨论前的状态。
- 若后续需要，可考虑重新加入：UDP 接收缓冲区增大、短期预测缓冲、诊断日志。

### 4.2 网络优化建议（待用户执行）

- Quest 3 与 PC 必须在同一 **5GHz WiFi**。
- PC 使用有线连接路由器。
- 减少同频段干扰（视频流、下载、其他 VR 设备）。
- Quest 头显中关闭 WiFi 省电模式。

### 4.3 软体手接入（双手：摇杆切换 + A/X 执行 + B/Y 归位 Open）

- 状态：Python 端已接入，Unity APK **无需改动**（已在发送 `stick:rx,ry,lx,ly` 连续摇杆数据）。
- 手势配置来源：`~/time_control/gestures.json`。
  - 右手只使用名字后缀为 `_right` 且**不以 `open` 开头**的手势。
  - 左手只使用名字后缀为 `_left` 且**不以 `open` 开头**的手势。
  - 当前可用非 open 手势示例：右手 `[three_right, grasp_right]`，左手 `[three_left, grasp_left]`。
- 运行前必须先启动软手串口桥：
  ```bash
  cd /home/chamber/time_control
  python3 soft_hand_bridge.py --port /dev/ttyACM0 --baud 115200
  ```
- 按键映射（deadman 模式下，机械臂 trigger 使能逻辑不变）：
  - **摇杆左右**（右手右摇杆 / 左手左摇杆）：在 open 状态下切换当前手势；非 open 状态会被拒绝，防止带压切换。
  - 右手 **A**：执行当前选中的右手手势一次；重复按 A 会被忽略，直到切换手势或 B 归位 open（防充爆）。
  - 右手 **B**：先发送 `DEFLATE,1` 放气，再发送 `open_right` 完整命令，回到 open 状态并解锁切换/执行。
  - 左手 **X**：执行当前选中的左手势一次；重复按 X 会被忽略，直到切换手势或 Y 归位 open。
  - 左手 **Y**：先发送 `DEFLATE,0` 放气，再发送 `open_left` 完整命令，回到 open 状态并解锁切换/执行。
- 软手命令格式：`hand,t1,...,t9,s1,s2\n`（12 字段）；放气：`DEFLATE,hand`。
- 安全状态机：
  - 启动默认 `_is_open=True`，允许切换手势。
  - A/X 执行手势后 `_is_open=False`、`_gesture_executed=True`：禁止切换、禁止重复执行同一手势。
  - B/Y 执行 open 后 `_is_open=True`、`_gesture_executed=False`：恢复切换与执行权限。
  - 摇杆切换新手势后 `_gesture_executed=False`（仍处于 open 状态）：允许执行新手势一次。

### 4.4 IK 相关注意事项

- 当前 IK 库：`nero_ik_pink.py`（Pinocchio + Pink）。
- `rot_weight=0.3` / `PostureTask cost=1e-3` 是原始配置。
- 7-DOF 冗余臂存在多解族；若后续出现关节扭动，可提高 `PostureTask cost` 或 `rot_weight`。

### 4.5 历史已修复问题

- 双手 button UDP 端口冲突：已在 `dual_teleop.py` 中改为**单个共享 button socket**，避免左右手绑定同一端口导致事件随机分发。
- Button A toggle 边沿检测：已修复，避免 60Hz UDP 包导致连续翻转。
- 相对模式旋转：已修复为增量映射，避免每次 trigger 按下时姿态跳变。

---

## 5. 代码风格与约定

- Python 3.10+ 类型注解可用，但需保持 ROS2 Jazzy 环境兼容。
- 所有 ROS2 日志通过 `self._node.get_logger()` 输出。
- 坐标系：
  - VR（Unity）：Y-up，右手坐标系。
  - 机械臂基座：Z-up（由 URDF 定义）。
  - 校准文件 `~/nero_vr_R_align.npy`（3×3）将 VR 旋转映射到机械臂基座。
- 默认控制频率：`VR_FREQ = 60 Hz`。

---

## 6. 常见调试命令

```bash
# 测试 UDP 是否到达
ros2 run nero_vr_teleop test_vr_connection

# 无 ROS 的 UDP 接收测试
python3 /home/chamber/agx_arm_ws/src/nero_vr_teleop/nero_vr_teleop/test_receiver.py

# 重新校准 R_align
ros2 run nero_vr_teleop calibrate_vr
```

---

## 7. 继续开发时的检查清单

接手任务时请先确认：

1. 是否已 `source /home/chamber/agx_arm_ws/install/setup.bash`？
2. 当前关注的是笛卡尔模式（`use_ik:=false`）还是关节 IK 模式（`use_ik:=true`）？
3. 用户是否已解决网络问题？（可先运行 `test_vr_connection` 看 UDP 是否稳定）
4. 修改前是否已检查本文件和 `README.md`（如有）？

---

## 8. 维护约定：如何保持本文件实时更新

`AGENTS.md` 不会自动同步代码变更，需要开发者在每次改动后手动维护。建议遵循以下规则：

### 8.1 必须更新本文件的场景

- 新增/删除 launch 参数、ROS2 topic、服务或节点入口
- 修改核心控制逻辑（坐标映射、增量/绝对模式、IK 策略、安全限制）
- 引入新的外部依赖（pip/conda/rosdep）
- 修复了长期存在的已知问题，或发现了新的已知问题
- 修改了构建/运行命令或校准流程
- 调整了性能相关的默认值（如 `max_step_pos`、`VR_FREQ`、`max_dq_per_frame` 等）

### 8.2 不需要更新的场景

- 纯格式整理、注释补充、变量重命名
- 临时调试日志的增删
- 单文件内部的局部算法优化，未改变接口或行为

### 8.3 更新流程建议

1. **开始任务前先读**：新 Agent 先完整阅读本文件，确认上下文。
2. **开发中记录**：在改动过程中随手记下会影响他人的要点。
3. **收尾必检查**：任务完成后，通读本文件，确认：
   - 第 2 节的关键文件/参数是否仍然准确？
   - 第 4 节的已知问题/决策是否需要增删？
   - 第 6 节的调试命令是否还适用？
   - 第 9 节的变更日志是否需要新增条目？
4. **及时提交变更日志**：在每次任务结束后，在下方 `变更日志` 中追加一行，简述改动。

### 8.4 如果项目接入 git（推荐）

建议将本项目初始化为 git 仓库并定期提交：

```bash
cd /home/chamber/agx_arm_ws/src/nero_vr_teleop
git init
git add .
git commit -m "Initial nero_vr_teleop baseline"
```

接入 git 后：
- 可在 `git diff` 中直观看到代码与 `AGENTS.md` 是否同步变更。
- 可添加简单的 pre-commit 检查：若代码有修改而 `AGENTS.md` 未修改，提示开发者确认。
- 多人/多窗口协作时，每个 Agent 都能基于同一基线继续开发。

---

## 9. 变更日志

| 日期 | 改动内容 | 影响范围 |
|------|---------|---------|
| 2026-06-02 | 创建 `AGENTS.md`，记录项目上下文与当前决策 | 文档 |
| 2026-06-24 | 接入软体手：右手 A=grasp1、B=放气；Unity APK 加 B 键；更新 launch 参数；修复 `soft_hand_deflate_servos` 数组类型 | Python/Unity/文档 |
| 2026-06-25 | 双手软手：左手柄 X=grasp2_left、Y=放气；Unity APK 加 Y 键；hand_id 按 side 自动推断；移除 X 键急停 | Python/Unity/文档 |
| 2026-06-25 | 双手软手：左手柄 X=grasp1、Y=放气；Unity APK 加 Y 键；hand_id 按 side 自动推断；移除 X 键急停 | Python/Unity/文档 |
| 2026-06-26 | 软体重构：摇杆左右切换手势（open 状态才可切）；A/X 执行当前手势（同一手势防重复充气）；B/Y 先 DEFLATE 再执行 open 手势；手势来源为 `~/time_control/gestures.json` 中对应 side 的非 open 手势 | Python/文档 |
| 2026-06-29 | A/X 按住连续执行手势：固定 10 步、150ms 间隔、舵机从 open 线性插值、10 步完成后锁定 | Python/文档 |

---

*最后更新：2026-06-29*
