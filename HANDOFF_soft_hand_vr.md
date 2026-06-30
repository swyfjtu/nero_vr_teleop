# HANDOFF — 软手 VR 遥操作（摇杆切换手势 + A/X 按住连续执行 + B/Y 归位 Open）

> 本文档供下一个 Agent 无缝衔接。最后更新：2026-06-29。
> 任务：用 Quest3 左右手柄遥操作双臂软手；手柄摇杆切换当前手势，A/X 按住连续 10 步执行，B/Y 归位 open。

---

## 0. 一句话状态

**Python 端（ROS2 工作空间）已改完并通过 `colcon build`。Unity APK 无需改动（已经在发送 `stick:` 包）。**

- ✅ `quest_parser.py`：新增 `parse_stick_state()` 解析 `stick:rx,ry,lx,ly`。
- ✅ `dual_teleop.py`：把摇杆状态按 side 分发给对应 operator。
- ✅ `nero_operator.py`：重构软手控制逻辑。
- ✅ `AGENTS.md`：更新按键映射与变更日志。
- ⬜ 实机测试（需要 Quest3 + 软手串口桥 + 双臂控制器）。

---

## 1. 手势配置

文件：`/home/chamber/time_control/gestures.json`

示例：
```json
{
  "open_right": { "chambers": [0,0,0,0,0,0,0,0,0], "servos": [65,30] },
  "open_left":  { "chambers": [0,0,0,0,0,0,0,0,0], "servos": [60,100] },
  "three_right":{ "chambers": [750,750,450,900,450,0,0,0,0], "servos": [40,50] },
  "three_left": { "chambers": [1050,600,300,300,750,0,0,0,0], "servos": [85,80] },
  "grasp_right":{ "chambers": [450,600,600,750,750,900,750,450,750], "servos": [35,50] },
  "grasp_left": { "chambers": [900,900,300,300,300,300,300,300,300], "servos": [95,85] }
}
```

- 名字以 `open` 开头的是归位手势，**不参与切换**。
- 右手只选后缀 `_right` 的非 open 手势；左手只选后缀 `_left` 的非 open 手势。
- 当前启动后右手候选项：`[three_right, grasp_right]`；左手：`[three_left, grasp_left]`。

---

## 2. 串口/软手协议（time_control.ino）

- **充气+舵机指令**：`hand,t1,t2,...,t9,s1,s2`（12 字段，逗号分隔，\n 结尾）
  - `hand`: 0=左手 / 1=右手
  - `t1~t9`: **本腔本次充气时长(ms)，0=不充**（增量语义，**重复发会累加充气，可能充爆！**）
  - `s1~s2`: 舵机**绝对**角度（0~180）
- **放气指令**：`DEFLATE,hand`（关所有泵+开所有阀门）
- 波特率 115200

---

## 3. VR 按钮/摇杆协议

真实源码：`/home/chamber/NeroVRTeleop/Assets/Scripts/NeroTeleopSender.cs`

当前协议：
- 位姿：`right:px,py,pz,qx,qy,qz,qw` / `left:...`
- 按钮状态：`btn:rTrig,lTrig,rGrip,lGrip,btnA,btnX,btnB,btnY,rStickClick,lStickClick`
- 摇杆轴：`stick:rx,ry,lx,ly`
- 上升沿事件：`right_trigger_press` / `left_trigger_press` / ... / `button_a_press` / `button_b_press` / `button_x_press` / `button_y_press`

本次改动**不需要改 Unity**，因为摇杆轴已在发送。

---

## 4. Python 端改动详情

### 4.1 `nero_vr_teleop/quest_parser.py`
- 新增 `parse_stick_state(raw_text) -> dict`：
  - 解析 `stick:rx,ry,lx,ly`。
  - 返回 `{"right_stick_x", "right_stick_y", "left_stick_x", "left_stick_y"}`。

### 4.2 `nero_vr_teleop/dual_teleop.py`
- `_button_loop` 中同时解析 `event` / `btn` / `stick`。
- 对 stick 状态按 operator side 分发：
  - right operator → `feed_stick_state({"right_stick_x": rx, "right_stick_y": ry})`
  - left operator → `feed_stick_state({"left_stick_x": lx, "left_stick_y": ly})`

### 4.3 `nero_vr_teleop/nero_operator.py`
- 新增 `_load_side_gestures(side)`：
  - 读取 `~/time_control/gestures.json`。
  - 过滤非 open、后缀匹配当前 side 的手势，按名字排序。
- `__init__` soft hand 部分：
  - 加载 side-specific 手势列表。
  - 若列表为空则禁用该侧软手并告警。
  - 状态：`self._is_open=True`、`self._soft_hand_step_idx=0`。
  - 连续执行参数：`self._soft_hand_step_interval=0.15`、`self._soft_hand_num_steps=10`。
  - 预加载 open 手势的 servos：`self._open_servos`，用于舵机插值。
  - 摇杆阈值：`self._stick_threshold=0.5`。
- 新增 `feed_stick_state(stick_state)`：
  - 沿边检测：`|x| > 0.5` 且 `|prev_x| <= 0.5` 时触发。
  - 仅当 `_is_open==True` 时允许切换，否则日志告警。
  - `x>0` 下一个，`x<0` 上一个；循环。
  - 切换后重置 `_soft_hand_step_idx=0`、`_soft_hand_button_pressed=False`。
- `_handle_event`：
  - right：`button_a_press` → 开始连续执行；`button_b_press` → open。
  - left：`button_x_press` → 开始连续执行；`button_y_press` → open。
- `_soft_hand_start_gesture()`：
  - 若 `_soft_hand_step_idx >= 10` 则忽略并告警（已完成）。
  - 设置 `_soft_hand_button_pressed=True`、`_is_open=False`。
- `_soft_hand_stop_gesture()`：
  - 设置 `_soft_hand_button_pressed=False`。
- `_soft_hand_step_tick()`（每 tick 调用）：
  - 若按钮按住且未到 10 步，每 150ms 发送下一步。
  - chambers 为当前手势目标值的 1/10。
  - servos 从 `_open_servos` 线性插值到目标 servo 角度，比例 `(step_idx+1)/10`。
  - 达到 10 步后停止。
- `_update_soft_hand_button_state()`（每 tick 调用）：
  - 从 `_button_state` 读取当前 A/X 状态。
  - 检测到松开时调用 `_soft_hand_stop_gesture()`。
- `_soft_hand_open()`：
  - 发送 `DEFLATE,{hand_id}` 放气。
  - 从 `gestures.json` 读取 `open_right`/`open_left` 并发送完整 open 命令（缺失则回退）。
  - 设置 `_is_open=True`、`_soft_hand_step_idx=0`、`_soft_hand_button_pressed=False`。

---

## 5. 状态机

```
启动 → _is_open=True, _soft_hand_step_idx=0
摇杆左右（open 状态）→ 切换当前手势 → _soft_hand_step_idx=0（_is_open 保持 True）
A/X 按下 → _soft_hand_button_pressed=True, _is_open=False
按住期间每 150ms → 发送第 k 步，_soft_hand_step_idx += 1
A/X 松开 → _soft_hand_button_pressed=False（停在当前进度）
10 步完成 → 即使仍按住也不再发送
A/X（已完成）→ 忽略，告警
摇杆（非 open）→ 忽略，告警
B/Y → DEFLATE + open → _is_open=True, _soft_hand_step_idx=0
```

---

## 6. 运行方式

```bash
# 终端1：软手串口桥（必须先起）
cd /home/chamber/time_control
python3 soft_hand_bridge.py --port /dev/ttyACM0 --baud 115200

# 终端2：构建
 cd /home/chamber/agx_arm_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select nero_vr_teleop --symlink-install
source install/setup.bash

# 终端2：双手 VR 遥操作
ros2 launch nero_vr_teleop vr_teleop.launch.py \
    enable_right:=true enable_left:=true \
    right_namespace:=right left_namespace:=left
```

---

## 7. 启动后应看到的日志

```text
Soft hand ENABLED on right arm: hand_id=1, gestures=[three_right, grasp_right], current=three_right, steps=10, interval=0.15s
Soft hand ENABLED on left arm: hand_id=0, gestures=[three_left, grasp_left], current=three_left, steps=10, interval=0.15s
```

操作日志示例：
```text
Soft hand gesture switched (right): three_right -> grasp_right
Soft hand START continuous (right): gesture=grasp_right, step=0/10
Soft hand COMPLETE (right): gesture=grasp_right
Soft hand OPEN (right, hand 1): gesture=open_right, servos=[65,30]
```

---

## 8. 验证命令

```bash
# py_compile
cd /home/chamber/agx_arm_ws/src/nero_vr_teleop
python3 -m py_compile nero_vr_teleop/quest_parser.py nero_vr_teleop/nero_operator.py nero_vr_teleop/dual_teleop.py launch/vr_teleop.launch.py

# 手动往 bridge 发命令测试（bridge 运行时）
ros2 topic pub --once /control/soft_hand_cmd std_msgs/String "data: '1,450,600,600,750,750,900,750,450,750,35,50'"
ros2 topic pub --once /control/soft_hand_cmd std_msgs/String "data: 'DEFLATE,1'"
```

---

## 9. 待办清单（下一个 Agent）

- [ ] 实机测试：双臂软手与机械臂同时运行。
- [ ] 验证摇杆切换只在 open 状态下生效。
- [ ] 验证按住 A/X 时每 150ms 发送一步，共 10 步。
- [ ] 验证 10 步完成后继续按住不再充气。
- [ ] 验证中途松开再按从当前进度继续。
- [ ] 验证 B/Y 先 DEFLATE 再发送 open 手势。
- [ ] 若摇杆过灵/过钝，微调 `self._stick_threshold`（当前 0.5）。

---

## 10. 文件改动清单

| 文件 | 状态 |
|---|---|
| `src/nero_vr_teleop/nero_vr_teleop/quest_parser.py` | ✅ 新增 `parse_stick_state` |
| `src/nero_vr_teleop/nero_vr_teleop/dual_teleop.py` | ✅ 分发 stick 状态 |
| `src/nero_vr_teleop/nero_vr_teleop/nero_operator.py` | ✅ 重构为按住连续 10 步执行 |
| `src/nero_vr_teleop/AGENTS.md` | ✅ 更新 |
| `src/nero_vr_teleop/HANDOFF_soft_hand_vr.md` | ✅ 更新 |
| Unity APK (`NeroTeleopSender.cs`) | 无需改动 |
