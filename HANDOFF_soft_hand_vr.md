# HANDOFF — 软手接入 VR 遥操作（右手 A=grasp1 / B=放气）

> 本文档供下一个 Agent 无缝衔接。最后更新：2026-06-24。
> 任务：把软体手接入 Quest3 VR 遥操作，右手柄 **A 键** 抓握手势 grasp1，**B 键** 放气+舵机回(30,30)。

---

## 0. 一句话状态

**Python 端（ROS2 工作空间）全部改完并通过 py_compile。Unity 端（VR APK 源码）尚未改动 —— 这是唯一阻塞项，需改完后重编 APK 装到 Quest3 才能按 B 键。**

- ✅ Python 端 4 个文件改完，已 `py_compile` 通过。
- ⬜ Unity 源码改动 1 个文件，**代码我已设计好（见第 4 节），但尚未写入文件**（因余额不足中断）。
- ⬜ 未 `colcon build`，未实机测试。
- ⬜ AGENTS.md 变更日志未追加。

---

## 1. 任务背景

- 项目：Meta Quest3 遥操作 Nero 机械臂（ROS2 Jazzy）。
- 工作空间：`/home/chamber/agx_arm_ws/src/nero_vr_teleop`
- 软体手固件：`/home/chamber/time_control/time_control.ino`（9 气腔 + 2 舵机 × 双手，已烧录，串口 `/dev/ttyACM0`）。
- 用户把**右手软手**装到了**右臂**末端，hand_id = **1**。
- 已有 ROS2 桥接节点 `soft_hand_bridge.py`：订阅 `/control/soft_hand_cmd`（std_msgs/String）→ 转串口发 Arduino。

## 2. 串口/软手协议（time_control.ino）

- **充气+舵机指令**：`hand,t1,t2,...,t9,s1,s2`（12 字段，逗号分隔，`\n` 结尾）
  - `hand`: 0=左手 / 1=右手
  - `t1~t9`: **本腔本次充气时长(ms)，0=不充**（增量语义，**重复发会累加充气，可能充爆！**）
  - `s1~s2`: 舵机**绝对**角度（0~180）
- **放气指令**：`DEFLATE,hand`（关所有泵+开所有阀门）
- 波特率 115200

### grasp1 手势（已存在 `~/time_control/gestures.json`）
```json
"grasp1": { "chambers": [450,600,600,750,750,900,750,450,750], "servos": [35,50] }
```

## 3. VR 按钮协议（真实 Unity 源码确认）

真实源码：`/home/chamber/Documents/xwechat_files/wxid_cxy045ee0rad22_e9ce/msg/file/2026-06/NeroVRTeleop/Assets/Scripts/NeroTeleopSender.cs`（UDP 版，8075 字节）。

**当前协议（改动前）**：
- 位姿：`right:px,py,pz,qx,qy,qz,qw` / `left:...`
- 按钮状态：`btn:rTrig,lTrig,rGrip,lGrip,btnA,btnX`（6 字段）
- 上升沿事件：`right_trigger_press` / `left_trigger_press` / `right_grip_press` / `left_grip_press` / `button_a_press` / `button_x_press`

**⚠️ 关键阻塞：B 键当前完全不发送。** 源码只读 `primaryButton`（A/X），没读 `secondaryButton`（B/Y），没发 B 事件。要按 B 放气，**必须改 Unity 源码**。

---

## 4. ⬜ 待做：Unity 源码加 B 键（阻塞项）

文件：`/home/chamber/Documents/xwechat_files/wxid_cxy045ee0rad22_e9ce/msg/file/2026-06/NeroVRTeleop/Assets/Scripts/NeroTeleopSender.cs`

> 注意：`/home/chamber/Documents/nero_quest_unity_app/` 和 `/home/chamber/Documents/for_windows_kimi/` 下的同名文件是旧版 ZMQ 版（4784 字节），**不是当前 APK 用的源码，别改错**。

三处改动（基于实际文件，行号可能因编辑微移，按代码内容定位）：

**(1) L34 附近，prev 状态声明加 prevButtonB**
```csharp
// 原：
private bool prevRightTrigger, prevLeftTrigger, prevRightGrip, prevLeftGrip, prevButtonA, prevButtonX;
// 改为：
private bool prevRightTrigger, prevLeftTrigger, prevRightGrip, prevLeftGrip, prevButtonA, prevButtonX, prevButtonB;
```

**(2) L106~121 按钮读取，加 btnB（右手 secondaryButton）**
```csharp
// 原 L107：
bool rTrigger = false, lTrigger = false, rGrip = false, lGrip = false, btnA = false, btnX = false;
// 改为（加 btnB）：
bool rTrigger = false, lTrigger = false, rGrip = false, lGrip = false, btnA = false, btnX = false, btnB = false;
```
在 rightDevices 块内（L113 `d.TryGetFeatureValue(CommonUsages.primaryButton, out btnA);` 之后）加：
```csharp
            d.TryGetFeatureValue(CommonUsages.secondaryButton, out btnB);
```

**(3) L122 btn 包末尾加 btnB（7 字段）**
```csharp
// 原：
string btnMsg = $"btn:{Bool01(rTrigger)},{Bool01(lTrigger)},{Bool01(rGrip)},{Bool01(lGrip)},{Bool01(btnA)},{Bool01(btnX)}";
// 改为：
string btnMsg = $"btn:{Bool01(rTrigger)},{Bool01(lTrigger)},{Bool01(rGrip)},{Bool01(lGrip)},{Bool01(btnA)},{Bool01(btnX)},{Bool01(btnB)}";
```

**(4) L129~130 上升沿事件后，加 button_b_press**
```csharp
if (btnA && !prevButtonA) QueueSend(buttonUdp, buttonEndPoint, "event:button_a_press");
if (btnB && !prevButtonB) QueueSend(buttonUdp, buttonEndPoint, "event:button_b_press");  // 新增
```

**(5) L132~134 prev 更新，加 prevButtonB**
```csharp
prevButtonA = btnA; prevButtonX = btnX; prevButtonB = btnB;  // 末尾加 prevButtonB = btnB;
```

改完后：**用 Unity 打开 NeroVRTeleop 项目 → Build APK → adb install 到 Quest3**。

---

## 5. ✅ 已完成：Python 端改动（4 文件，已 py_compile 通过）

### 5.1 `nero_vr_teleop/quest_parser.py`
- `parse_button_state()` 支持 **6 或 7 字段**：第 7 字段 → `"button_b"`（6 字段旧 APK 时 button_b=False，向后兼容）。
- 文件头 docstring 同步更新。

### 5.2 `nero_vr_teleop/nero_operator.py`（核心）
- import 加 `json` 和 `from std_msgs.msg import String`。
- 模块级新增：
  - `DEFAULT_GRASP1_CHAMBERS / DEFAULT_GRASP1_SERVOS / DEFAULT_DEFLATE_SERVOS`（硬编码默认值，与 gestures.json 一致）。
  - `_build_soft_hand_cmd(hand, chambers, servos)` → 12 字段命令。
  - `_load_grasp1_gesture()` → 优先读 `~/time_control/gestures.json`，找不到用默认值。
- `__init__` 新增参数：`soft_hand_enabled(默认True)` / `soft_hand_hand_id(默认1)` / `soft_hand_side(默认"right")` / `soft_hand_cmd_topic` / `soft_hand_deflate_servos(默认[30,30])`。
  - **仅当 `self._side == soft_hand_side` 才创建 publisher 并激活**（默认只右手 operator 生效）。
  - 状态锁 `self._soft_hand_grasped = False`。
- `_handle_event()`：在 deadman 模式下，`button_a_press` → `_soft_hand_grasp()`，`button_b_press` → `_soft_hand_deflate()`。
  - ⚠️ **软手 A 键只在 deadman 模式生效**（非 deadman 模式 A 键被用作 teleop toggle，避免冲突）。
- 新方法：
  - `_soft_hand_grasp()`：检查 `_soft_hand_grasped` 锁 → **重复按 A 忽略（防充爆）** → 发 grasp1 → 置锁。
  - `_soft_hand_deflate()`：发 `DEFLATE,1` + 紧接 `1,0×9,30,30` → **解锁 A**（下次可再抓）。

**安全设计**：A 键上升沿单发（协议层）+ `_soft_hand_grasped` 状态锁 = **双重防充爆**；只右手 operator 创建 publisher。

### 5.3 `nero_vr_teleop/dual_teleop.py`
- declare_parameter 4 个 soft_hand 参数 + 读取 + 透传给**左右两个** operator（左 operator 因 side 不匹配不会激活，安全）。
- 启动日志加 soft_hand 状态。

### 5.4 `launch/vr_teleop.launch.py`
- 加 5 个 `DeclareLaunchArgument` + **全部传入 parameters 块**（确认已补全，光声明不传参不生效）。

---

## 6. 运行方式（实施后）

```bash
# 终端1：软手串口桥接（必须先起）
cd /home/chamber/time_control
python3 soft_hand_bridge.py --port /dev/ttyACM0 --baud 115200

# 终端2：构建（Python 端改过需重新 build）
cd /home/chamber/agx_arm_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select nero_vr_teleop --symlink-install
source install/setup.bash

# 终端2：VR 遥操作（带软手，默认右手）
ros2 launch nero_vr_teleop vr_teleop.launch.py
```
- 右手 **trigger**（deadman）：激活右臂运动。
- 右手 **A**：抓握 grasp1（一次，再按忽略）。
- 右手 **B**：放气 + 舵机回(30,30) + 解锁 A（可再抓）。

---

## 7. 待办清单（下一个 Agent）

- [ ] **改 Unity 源码加 B 键**（见第 4 节，逐条照抄）→ 重编 APK → 装到 Quest3。
- [ ] `colcon build --packages-select nero_vr_teleop --symlink-install`。
- [ ] AGENTS.md 第 9 节变更日志追加一行（右手 A=grasp1/B=放气接入；需重编 APK；运行时需同启 soft_hand_bridge.py）。
- [ ] 实机测试：先单测 bridge 能否收 `/control/soft_hand_cmd`；再测 A 抓 / B 放。
- [ ] 验证：旧 APK（无 B）时，A 抓握可用、B 放气不可用（兼容性）。

## 8. 验证命令

```bash
# py_compile（已通过）
cd /home/chamber/agx_arm_ws/src/nero_vr_teleop
python3 -m py_compile nero_vr_teleop/quest_parser.py nero_vr_teleop/nero_operator.py nero_vr_teleop/dual_teleop.py launch/vr_teleop.launch.py

# 手动往 bridge 发命令测试（bridge 运行时）
ros2 topic pub --once /control/soft_hand_cmd std_msgs/String "data: '1,450,600,600,750,750,900,750,450,750,35,50'"
ros2 topic pub --once /control/soft_hand_cmd std_msgs/String "data: 'DEFLATE,1'"
```

## 9. 文件改动清单

| 文件 | 状态 |
|---|---|
| `src/nero_vr_teleop/nero_vr_teleop/quest_parser.py` | ✅ 改完 |
| `src/nero_vr_teleop/nero_vr_teleop/nero_operator.py` | ✅ 改完 |
| `src/nero_vr_teleop/nero_vr_teleop/dual_teleop.py` | ✅ 改完 |
| `src/nero_vr_teleop/launch/vr_teleop.launch.py` | ✅ 改完 |
| `Documents/.../NeroVRTeleop/Assets/Scripts/NeroTeleopSender.cs` | ⬜ **未改（唯一阻塞项）** |
| `src/nero_vr_teleop/AGENTS.md` | ⬜ 变更日志未追加 |
