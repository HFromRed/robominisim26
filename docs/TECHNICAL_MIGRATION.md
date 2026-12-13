# Grain_shooting 迁移技术文档（含识别与打靶教程）

日期：2026-12-08（更新于 18:20）
项目目录：`/home/hsy-ghost/Projects/Grain_shooting`
上游基线：`tianze-dev/robomini_sim`（提交 `7cb65610682e4e8ed74bf958864138d2b225c704`）

> 说明：早期构建残留在 `~/Grain_shooting` 的缓存曾导致 colcon/CMake 报错，当前唯一有效工程目录是 **`~/Projects/Grain_shooting`**。所有命令默认在此目录下执行。

## 1. 目标与范围

把 ROBOMINI 自瞄仿真平台从 **Ubuntu 24.04 + ROS 2 Jazzy + Gazebo Harmonic（gz-sim 8 / gz-transport 13）** 迁移到 **Ubuntu 26.04 + ROS 2 Lyrical Luth + Gazebo Jetty（gz-sim 10 / gz-transport 15）**。

迁移目标：

1. 保持 Gazebo 相机图像发布与 ROS 视觉算法接口不变。
2. 保持能量机关、灯效、命中判定、计分、弹药与阶段切换的打靶全仿真。
3. 保持 yaw/pitch 两轴云台运动与前馈控制接口。
4. 为后续帧率优化留出清晰入口，本次不改默认相机参数和物理步长。

范围外：仓库本身**不包含图像识别算法**，只提供 `/camera/image_raw`、`/camera/camera_info` 和 `/vision_to_gimbal`、`/gimbal_to_vision` 接口；识别节点由算法侧接入（第 7 节给出可直接用的接入模板）。

## 2. 本机环境核对（已安装完成）

| 项目 | 实测值 | 说明 |
|---|---|---|
| 操作系统 | Ubuntu 26.04.1 LTS（resolute） | 目标系统一致 |
| ROS 发行版 | `lyrical`，`/opt/ros/lyrical` | Tier 1 平台 |
| 系统 Python | `/usr/bin/python3` = 3.14.4 | ROS 包按 3.14 编译，`em`/`typing_extensions` 等依赖齐全 |
| Shell 默认 Python | WorkBuddy 的 3.13.12 | **陷阱**：直接用它跑 colcon 会因缺 `em` 失败，见第 5 节 |
| GCC / G++ | 15.2.0 | 已安装，`robomini_interfaces` 可编译 |
| CMake | 4.2.x | 最低版本已提升 |
| Gazebo | `gz sim --versions` = **10.7.0** | 由 `ros-lyrical-gz-sim-vendor` 提供 |
| gz-transport | 15.2.0 | 由 `ros-lyrical-gz-transport-vendor` 提供 |
| ros_gz | 3.0.12（bridge / image / sim / interfaces 全装） | 桥接可用 |
| OpenCV | 系统 Python 下 4.10.0 | 识别教程可直接用 |
| gz 命令路径 | `/opt/ros/lyrical/opt/gz_tools_vendor/bin/gz` | source ROS 后可用 |

## 3. 已做的改动

| 文件 | 改动 | 原因 |
|---|---|---|
| `scripts/build.sh` | 默认 `ROS_SETUP` 由 jazzy 改为 lyrical | 构建必须加载目标 ROS 环境 |
| `scripts/build.sh` | **新增** `export PATH="/usr/bin:/bin:$PATH"` | 避免 IDE/WorkBuddy 的 Python 3.13 抢占 PATH，导致 `rosidl_adapter` 找不到 `em` |
| `gz_plugins/CMakeLists.txt` | `find_package(gz-sim8/13/10/7/5)` 改为无版本号 `gz-sim/gz-transport/gz-msgs/gz-math/gz-common`；链接目标改为 `gz-sim::gz-sim` 等 | Jetty 起 CMake 包名与 imported target 去掉主版本号 |
| `gz_plugins/src/RobominiSim.cc` | **新增** `<functional>`；4 处 `Subscribe<gz::msgs::StringMsg>(topic, lambda)` 改为 `Subscribe(topic, std::function<...>(lambda))` | transport15 API 破坏性变更，见第 4 节 |
| `ros2_ws/src/robomini_interfaces/CMakeLists.txt` | `cmake_minimum_required` 3.8 → 3.16 | 消除 CMake 4.x 弃用警告 |
| `ros2_ws/src/robomini_sim/setup.py` | 删除已弃用的 `tests_require=["pytest"]` | 消除 Lyrical 下构建警告 |
| `README.md` | 更新为 26.04/Lyrical/Jetty，补充环境准备与迁移说明 | 入口文档与新平台一致 |
| `scripts/setup_ubuntu26.sh` | 新增依赖安装脚本 | 一键安装 ROS Lyrical + Jetty + ros_gz + OpenCV/pytest |
| `docs/TECHNICAL_MIGRATION.md` | 本文档 | 记录改动依据、验证状态、识别与打靶教程 |

**未改动**：Gazebo 世界 `worlds/robomini.sdf`、模型资产、`config/bridge.yaml`、ROS 消息定义、`launcher_node.py`/`rune_referee.py`/`rune_state_machine.py` 业务逻辑。最大限度保证仿真行为一致。

## 4. 关键修复：gz-transport15 的 Subscribe API

### 现象

```
RobominiSim.cc:490:26: error: cannot convert 'std::string' to 'gz::msgs::StringMsg&&'
  this->node->Subscribe<gz::msgs::StringMsg>(
      this->TopicPath("/rune/" + teamName + "/mode"), [](...) {...});
```

### 根因

transport13（Harmonic）的签名是 `Subscribe<MessageT>(topic, callback)`，消息类型作为显式模板参数。

transport15（Jetty）把它改成纯可变参数转发：

```cpp
template <typename ...Args>
bool Node::Subscribe(Args && ...args) {
  return this->SubscribeImpl(std::forward<Args>(args)...) != nullptr;
}
```

于是 `Subscribe<gz::msgs::StringMsg>(topic, lambda)` 会把第一个形参实例化成 `StringMsg&&`，而实参是 `std::string`（topic），无法转换。同时 `SubscribeImpl` 的重载只接受 **函数指针 / `std::function` / 成员函数指针**，不接受裸 lambda。

### 修复

```diff
+#include <functional>
+
-      this->node->Subscribe<gz::msgs::StringMsg>(
-          this->TopicPath("/rune/" + teamName + "/mode"),
-          [this, team](const gz::msgs::StringMsg &_msg)
-          { this->OnRuneMode(team, _msg); });
+      this->node->Subscribe(
+          this->TopicPath("/rune/" + teamName + "/mode"),
+          std::function<void(const gz::msgs::StringMsg &)>(
+              [this, team](const gz::msgs::StringMsg &_msg)
+              { this->OnRuneMode(team, _msg); }));
```

4 处订阅（rune mode、rune lights、launcher gimbal、launcher fire）同样处理。`Advertise<gz::msgs::StringMsg>(topic)` 的 API 未变，无需修改。

> 这类修复要在 `Subscribe` 上**去掉**显式模板参数、把 lambda **包进 `std::function`**。以后遇到其它 transport 消息类型的订阅照此办理。

## 5. 构建与运行

```bash
cd /home/hsy-ghost/Projects/Grain_shooting
source /opt/ros/lyrical/setup.bash
bash scripts/build.sh                 # 插件 + ROS 工作区一次完成

source ros2_ws/install/setup.bash
ros2 launch robomini_sim sim.launch.py              # 无头
ros2 launch robomini_sim sim.launch.py gui:=true    # 带 GUI（需 DISPLAY）
```

常用 launch 参数：

| 参数 | 默认 | 说明 |
|---|---|---|
| `side` | `blue` | `blue`/`red` |
| `gui` | `false` | `true` 打开 gz GUI |
| `render_backend` | `auto` | `auto`/`gpu`/`cpu`；无 NVIDIA EGL 时回退 llvmpipe |
| `control_mode` | `auto` | `auto`/`manual`，决定得分档 |
| `ammo_mode` / `ammo_quota` | `unlimited` / `10` | counting 模式的发射额度 A |
| `auto_advance` | `true` | 阶段完成后自动推进 |
| `partition` | `robomini` | 多实例/多人并行时**必须不同**，否则 gz 话题串扰 |
| `camera_image_topic` / `camera_info_topic` | 空 | 覆盖桥接的 gz 相机话题 |

**Python 环境陷阱**：如果在 IDE 内置终端里 `ros2 launch` 报 `ModuleNotFoundError: No module named 'em'` 或 `typing_extensions`，先执行 `export PATH="/usr/bin:/bin:$PATH"` 再 `source /opt/ros/lyrical/setup.bash`。`scripts/build.sh` 已内置这个修正。

若只装了 `gz-sim10-server` 而无 `gz` 命令，需把 launch 里的 `["gz","sim",...]` 改为 `/usr/libexec/gz/sim10/gz-sim-server`。本机 `gz` 可用，无需改。

## 6. 验证状态（全部通过）

| 验证项 | 结果 |
|---|---|
| 源码复制完整性 | 通过（73 个非 git 文件一致） |
| Shell / Python 语法 | 通过 |
| gz 插件编译 | **通过**：`librobomini_sim_system.so` 8.5 MB，安装于 `gz_plugins/install/lib` |
| ROS 工作区构建 | **通过**：`robomini_interfaces` + `robomini_sim` 2 包全部 finished |
| launch 资源发现 | **通过**：自动找到 sim_root、插件目录、bridge.yaml |
| 运行时仿真闭环 | 未执行（需在带显示/GPU 的环境启动并做回归，见第 9 节） |

## 7. 图像识别教程

### 7.1 图像从哪来

`assets/models/launcher/model.sdf` 中相机挂在 `pitch_link` 上，**随云台一起转动**：

| 属性 | 值 |
|---|---|
| 分辨率 | 1280×720 |
| 帧率 | 60 Hz |
| 像素格式 | `R8G8B8` |
| 水平 FOV | 1.047198 rad（60°） |
| 近/远裁剪 | 0.02 / 100 m |
| gz 图像话题 | `/world/<world>/model/launcher_<side>/link/pitch_link/sensor/camera/image` |
| ROS 图像话题 | `/camera/image_raw`（`sensor_msgs/Image`） |
| ROS 相机内参 | `/camera/camera_info`（`sensor_msgs/CameraInfo`） |

bridge.yaml 把 gz `gz.msgs.Image` 映射为 ROS `sensor_msgs/Image`。IMU（200 Hz）在 `/sim/launcher_imu`，**算法侧不要订阅它**，姿态已合并进 `/gimbal_to_vision.q`。

### 7.2 先确认图像链正常

```bash
source /opt/ros/lyrical/setup.bash
source ros2_ws/install/setup.bash
export PATH="/usr/bin:/bin:$PATH"
ros2 launch robomini_sim sim.launch.py gui:=true     # 终端 A

ros2 topic hz /camera/image_raw        # 终端 B，应接近 60 Hz
ros2 topic bw /camera/image_raw        # 原始 1280*720*3 ≈ 2.76 MB/帧，60Hz ≈ 166 MB/s
ros2 topic echo /camera/camera_info --once
```

### 7.3 最小识别节点（OpenCV 模板）

仓库不含识别算法。下面这个节点演示完整链路：订阅图像 → 用 CameraInfo 内参把像素坐标反投影成云台角度 → 发布 `/vision_to_gimbal`。可直接保存为 `ros2_ws/src/robomini_sim/robomini_sim/vision_template.py` 并在 `setup.py` 的 `entry_points` 里加：

```
'console_scripts': [..., 'vision_template = robomini_sim.vision_template:main']
```

```python
#!/usr/bin/env python3
"""识别接入模板：图像 -> 目标像素 -> 云台角度 -> /vision_to_gimbal。

只演示接口；把 _detect() 换成你自己的 YOLO / 颜色识别即可。
"""
import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from cv_bridge import CvBridge
from robomini_interfaces.msg import VisionToGimbal, GimbalToVision


class VisionTemplate(Node):
    def __init__(self):
        super().__init__('vision_template')
        self.bridge = CvBridge()
        self.cx = None                      # 光心，来自 CameraInfo.k[2]
        self.fx = None                      # 焦距像素，来自 CameraInfo.k[0]
        self.gimbal = None                  # 最新云台实测角，用于闭环
        self.create_subscription(Image, '/camera/image_raw', self.on_image, 10)
        self.create_subscription(CameraInfo, '/camera/camera_info', self.on_info, 10)
        self.create_subscription(GimbalToVision, '/gimbal_to_vision', self.on_gimbal, 10)
        self.pub = self.create_publisher(VisionToGimbal, '/vision_to_gimbal', 10)

    def on_info(self, msg):
        self.cx = msg.k[2]
        self.fx = msg.k[0]

    def on_gimbal(self, msg):
        self.gimbal = msg

    def _detect(self, bgr):
        """返回目标中心像素 (u, v)；没有目标返回 None。
        示例：找红色灯（红灯是 pending 靶的标志）。实际项目请换成 YOLO 输出。"""
        import cv2
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, (0, 150, 120), (10, 255, 255))
        moments = cv2.moments(mask)
        if moments['m00'] < 50:
            return None
        return (moments['m10'] / moments['m00'], moments['m01'] / moments['m00'])

    def on_image(self, msg):
        if self.cx is None or self.fx is None:
            return
        bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        target = self._detect(bgr)
        out = VisionToGimbal()
        if target is None:
            out.mode = 0                    # 不控制
            self.pub.publish(out)
            return
        u, _v = target
        # 小角近似：相机光轴相对 pitch_link 前向，偏航角增量 = atan((u-cx)/fx)
        delta_yaw = math.atan((u - self.cx) / self.fx)
        # 若已有云台反馈，做闭环：目标角 = 当前角 + 像素偏差
        base_yaw = self.gimbal.yaw if self.gimbal else 0.0
        base_pitch = self.gimbal.pitch if self.gimbal else 0.0
        out.mode = 1                        # 1=控制云台不开火；2=控制云台且开火
        out.yaw = base_yaw + delta_yaw
        out.pitch = base_pitch
        out.yaw_vel = 0.0                   # 可选前馈 rad/s
        out.yaw_acc = 0.0                   # rad/s^2
        out.pitch_vel = 0.0
        out.pitch_acc = 0.0
        self.pub.publish(out)


def main():
    rclpy.init()
    node = VisionTemplate()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
```

**接口要点**

- `VisionToGimbal`：`uint8 mode` + `float64 yaw, yaw_vel, yaw_acc, pitch, pitch_vel, pitch_acc`，**角度 rad、角速度 rad/s、角加速度 rad/s²**。
- `mode`：`0`=不控制；`1`=控制云台不开火；`2`=控制云台且开火（发射按 3 发/s 上限节流）。
- `launcher_node` 会按 `yaw_limit_deg=90`、`pitch_min=-10°`、`pitch_max=45°` 裁剪目标角，并检查 NaN/inf。
- `R8G8B8` → cv_bridge 的 `bgr8` 时要注意通道顺序；若要严格光学坐标系，检查 `camera_info.frame_id`，不符则用 bridge 的 `frame_id`/`override_frame_id` 覆盖。
- `/gimbal_to_vision` 以 100 Hz 发布，`q=[w,x,y,z]` 来自 200 Hz IMU，`yaw/pitch` 来自 20 Hz 关节状态。

### 7.4 性能调优入口（按收益排序）

1. **降相机分辨率/帧率**：`assets/models/launcher/model.sdf` 里 `1280×720@60` → `640×360@30`，数据量从 166 MB/s 降到约 21 MB/s（1/8），收益最大。
2. **渲染后端**：`render_backend:=gpu` 并确保 NVIDIA EGL；无 GPU 时 llvmpipe 是瓶颈。
3. **物理步长**：`worlds/robomini.sdf` 的 `max_step_size=0.001`（1000 步/s）可试 `0.002`，命中是扫掠检测但仍需回归。
4. **桥接层**：`ros_gz_bridge` YAML 无 `zero_copy` 字段；可换 `ros_gz_image image_bridge` + `compressed_image_transport`，但增加 CPU。`GZ_TRANSPORT_IMPLEMENTATION=zenoh` 可选，实测后再启用。
5. 先测基线再改：`ros2 topic hz/bw`、Gazebo RTF、识别 FPS、命中闭环延迟。

## 8. 打靶教程

### 8.1 参与者与话题全景

| 话题/服务 | 方向 | 类型 | 作用 |
|---|---|---|---|
| `/rune/<side>/mode` | ROS→GZ | `std_msgs/String` (JSON) | 机关模式与转速参数 |
| `/rune/<side>/lights` | ROS→GZ | String (JSON) | 5 个靶灯态 |
| `/rune/<side>/state` | GZ→ROS | String (JSON) | 插件 20 Hz 实际上报 |
| `/rune/<side>/hit` | GZ→ROS | String (JSON) | 几何命中事件 |
| `/launcher/<side>/gimbal` | ROS→GZ | String (JSON) | 云台目标角 + 前馈 |
| `/launcher/<side>/fire` | ROS→GZ | String (JSON) | 发射指令 `{"speed":12.0}` |
| `/launcher/<side>/state` | GZ→ROS | String (JSON) | 云台实测角度/速度/发球数 |
| `/rune/state` | 裁判发布 | `RuneState` | 20 Hz 裁判状态（供识别用） |
| `/rune/hit` | 裁判发布 | `RuneHit` | 判定后的有效命中与得分 |
| `/score` | 裁判发布 | `ScoreBoard` | 总分/各模式命中/罚分 |
| `/rune/set_mode` | 服务 | `SetRuneMode` | 强制切换模式（测试用） |
| `/rune/reset`、`/rune/next_stage`、`/sim/reset` | 服务 | `Trigger` | 复位/推进/重置世界 |

`rune_referee` 是权威裁判：插件只做几何命中，裁判按“是否命中唯一 pending 靶 + 发射是否合法”判分。`json_codec.py` 是 ROS↔GZ JSON 的**唯一**编解码入口，调试时不要手写字段。

### 8.2 四种模式与得分

| 模式 | 说明 | 得分（manual / auto） |
|---|---|---|
| `fixed` | 固定靶，5 靶全亮 | 15 / 30 |
| `random_fixed` | 随机位置固定靶，3 s 未命中换靶 | 20 / 40 |
| `small` | 小能量机关，靶随盘转动 | 25 / 50 |
| `big` | 大能量机关，转速 `a·sin(ω(t−t0))+(2.090−a)` | 30 / 60 |

`big` 模式合法范围：`a ∈ [0.780, 1.045]`，`omega ∈ [1.884, 2.000]`，传 0 表示随机。

### 8.3 快速开始：手动打靶闭环

终端 A 启动仿真（无头也能打，只要图像链和桥接正常）：

```bash
cd /home/hsy-ghost/Projects/Grain_shooting
source /opt/ros/lyrical/setup.bash && source ros2_ws/install/setup.bash
export PATH="/usr/bin:/bin:$PATH"
ros2 launch robomini_sim sim.launch.py control_mode:=auto ammo_mode:=unlimited
```

终端 B 观察状态：

```bash
ros2 topic echo /rune/state --once       # mode / target_angles / target_states / score
ros2 topic echo /score --once            # total / mode_hits / penalty / balls_fired
ros2 topic hz /rune/state                # 应约 20 Hz
```

终端 C 切模式并看机关响应：

```bash
ros2 service call /rune/set_mode robomini_interfaces/srv/SetRuneMode "{mode: 'small', a: 0.0, omega: 0.0}"
ros2 service call /rune/set_mode robomini_interfaces/srv/SetRuneMode "{mode: 'big', a: 0.9, omega: 1.95}"
ros2 service call /rune/next_stage std_srvs/srv/Trigger "{}"
ros2 service call /rune/reset std_srvs/srv/Trigger "{}"
```

终端 D 手动驱动云台 + 开火（验证不依赖识别算法的最小闭环）：

```bash
# 对准 yaw=0.15 rad / pitch=0.05 rad，前馈速度全部给 0
ros2 topic pub -1 /vision_to_gimbal robomini_interfaces/msg/VisionToGimbal \
  "{mode: 1, yaw: 0.15, pitch: 0.05, yaw_vel: 0.0, yaw_acc: 0.0, pitch_vel: 0.0, pitch_acc: 0.0}"

# mode=2 会同时开火（节流 3 发/s）；保持发布一段时间
ros2 topic pub /vision_to_gimbal robomini_interfaces/msg/VisionToGimbal \
  "{mode: 2, yaw: 0.0, pitch: 0.0, yaw_vel: 0.0, yaw_acc: 0.0, pitch_vel: 0.0, pitch_acc: 0.0}" -r 10
```

终端 E 看命中与计分：

```bash
ros2 topic echo /rune/hit --once         # target / valid / score / was_pending / ball / speed
ros2 topic echo /launcher/blue/state --once
ros2 topic echo /rune/blue/hit --once    # gz 原始几何命中 JSON
```

### 8.4 自动打靶（识别 → 云台 → 计分）全链路

1. 启动仿真（第 8.3 节终端 A），确认 `/camera/image_raw` 有数据。
2. 启动第 7.3 节的识别节点（把 `_detect()` 换成你的模型），它订阅 `/camera/image_raw` + `/gimbal_to_vision`，发布 `/vision_to_gimbal`。
3. 识别到 pending 靶时发 `mode=1` 跟踪，锁定后发 `mode=2` 开火。判断 pending 靶用 `/rune/state.target_states`（`1`=pending）和 `target_angles`（X-Z 平面极角，已含 hub_angle 旋转）。
4. 验证：

```bash
ros2 topic hz /vision_to_gimbal
ros2 topic hz /gimbal_to_vision          # 100 Hz
ros2 topic echo /rune/hit --once         # valid=true 且 score>0 即闭环成功
ros2 topic echo /score --once
```

5. 调用 `/rune/set_mode` 依次验证 `fixed → random_fixed → small → big` 四种模式，每种都打中并确认 `mode_hits[index]` 增长。

### 8.5 常见故障

| 现象 | 排查 |
|---|---|
| 图像无数据 | `ros2 topic hz /camera/image_raw`；检查渲染后端是否落到 llvmpipe、GUI 是否打开 |
| 云台不动 | `ros2 topic echo /launcher/blue/state --once` 看 `ready`；确认 `mode` 不是 0；检查目标角是否被裁剪到边界 |
| 开火但无命中 | `ros2 topic echo /rune/blue/hit` 看几何命中；靶在 `target_angles` 上且处于 pending 才计分 |
| 命中但 `valid=false` | 打错靶（非 pending）或超发；`ammo_mode:=counting` 时每超发 1 球扣 20 分 |
| 多实例互相干扰 | 每个实例用不同 `partition`，例如 `partition:=team1`、`team2` |
| 启动报 `No module named 'em'` | `export PATH="/usr/bin:/bin:$PATH"` 后重新 source，见第 5 节 |

## 9. 回归清单与风险

- [ ] 在带显示/GPU 环境启动 `gui:=true`，确认世界加载、插件无报错。
- [ ] 回归四种模式、灯效、命中/计分、reset/next_stage、红蓝双方、`partition` 隔离。
- [ ] 验证相机 `frame_id` 是否符合 REP-103 光学坐标系，不符则覆盖。
- [ ] Python 3.14 下验证 YOLO/PyTorch wheel（`cv2` 4.10 已可用）。
- [ ] 先采集基线再做第 7.4 节性能改动，一次只改一项。

主要风险：Jetty 下 ECM/渲染运行时行为需实机回归；无 GPU 时 720p60 渲染是瓶颈；识别算法需自行适配 Python 3.14 wheel。

## 10. 参考

- [robomini_sim 上游仓库](https://github.com/tianze-dev/robomini_sim)
- [Gazebo Jetty Ubuntu 安装说明](https://gazebosim.org/docs/jetty/install_ubuntu/)
- [Gazebo 与 ROS 安装配对](https://gazebosim.org/docs/latest/ros_installation/)
- [ROS 2 Lyrical Luth 发布公告](https://discourse.openrobotics.org/t/ros-2-lyrical-luth-released/55021)
- [ros_gz 分支支持表](https://github.com/gazebosim/ros_gz)
- [gz-sim Migration.md](https://github.com/gazebosim/gz-sim/blob/main/Migration.md)
- [Ubuntu 26.04 LTS 发布说明](https://documentation.ubuntu.com/release-notes/26.04/)
