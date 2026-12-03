# 交接文档：双足 VO 门控、GeoFlow 桥接卡、离线回放

写给：在 Ubuntu 22.04 上接手这条工作线的人（包括新开的 Claude Code 会话）。
来源：2026-12-02 至 12-03 在 Windows 上的一次长会话，分支 `sim-replay`。

新会话开场请说：**"先读 HANDOFF.md，再继续第 6 节的下一步。"**

---

## 1. 目标

Bumi 是双足机器人，走路时相机上下颠、pitch 会漂。目标有两个：

1. 在现有 `rgbd_odometry` 卡里加**落地冲击窗口 + 步态门控**，减少竖向抖动和 pitch 漂移。**不改任何接口契约。**
2. 做一张 **GeoFlow-SLAM 卡片**，作为对照算法。它必须是多机器人通用卡，不能要求每台机器人各自编译。

---

## 2. 现有 VO 是怎么实现的（读代码得出的结论）

调用链：卡片 `plugins/rgbd_odometry.py` → 会话 `plugins/rgbd_odometry_runtime.py:RgbdSession`
→ 子进程 RTAB-Map 原生 `rgbd_odometry`（打了 `native/rtabmap/*.patch`）。

- 卡片输入：`image/jpeg` + `image/depth-zlib`，可选 `sensor/imu` 和 `state/odom`。
  输出：`<root>/state/odom`（`motus.odom/1`）和 `<root>/status`。
- 视觉门 `EstimateGate.accept`：至少 10 个内点、协方差上限、连续性包络，恢复后要连续 3 帧。
- **只有接了相机 IMU 才走 ESKF**（`plugins/rgbd_fusion.py:ShortTermFusion` + `InertialFilter`）。
  `short_term_compensation` 默认值等于"是否接了 IMU"。
- 原生 `GroundHeight.h` 和 `vertical_odometry_core.patch` 只修正**建图**时的高度，不改在线 `state/odom`。

**双足问题的根因：**

- ESKF 初始化要求"低速窗口"（`_initialize`：速度不超过 0.05 m/s、陀螺不超过 0.1 rad/s）。
  机器人在走路时初始化不了，**必须站着启动**。
- 初始化时，重力和加速度计零偏取的是整个窗口的平均值。窗口里如果有落地冲击，
  就会得到错误的倾角和零偏，这是 pitch 漂移的主要来源。
- 走路时永远不满足整机静止条件，所以没有任何零速约束，竖向速度靠积分，一直在漂。

---

## 3. 已提交的改动（分支 `sim-replay`）

### 3.1 步态门控

| 文件 | 内容 |
|---|---|
| `perception/plugins/rgbd_gait_gate.py`（新） | `GaitGate`：用 IMU 的竖向比力和角速度，以中位数 + MAD 自适应识别支撑段和冲击。不假设步频。 |
| `perception/plugins/rgbd_fusion.py` | 4 个接入点，见下 |
| `perception/tests/test_rgbd_gait_gate.py`（新） | 18 个测试，包括"站立初始化 → 走路"的端到端场景 |

`rgbd_fusion.py` 的 4 个接入点：

1. `_initialize`：重力和零偏只用"踩实"的样本计算，见 `_planted()`。
2. `propagate`：冲击窗口内，加速度计过程噪声放大 `GAIT_IMPACT_NOISE_SCALE = 8`。
3. `_update`：冲击窗口内，增益矩阵中零偏那几行清零。注意清的是增益的行，不是 `h` 的列，清列没有效果。
4. `_gait_zero_velocity`：支撑段内做**只限世界竖向**的零速更新。

**安全边界：**

- 不改任何 topic、config 字段、`motus.odom/1` 字段、status 结构；
- 不拒帧，不新增 segment；
- 没有门控证据时，行为与原来逐位一致：预热不足 40 个样本、从未走过一步、或者整机静止更新已经生效，都属于这种情况。
- `vertical_still` 必须在完成至少一步之后才为真，这是为了不破坏站立时的行为。
  `test_rgbd_partial_geometry` 就是靠这一点通过的。

**测试情况：** 有一批测试在基线（未修改的 HEAD）上本来就失败，大约 25 个失败、81 个错误，
主要是 ROS 和 Windows 环境问题。基线和改动后结果完全一致，新增的测试全部通过。

**已知限制：**

- 持续爬坡时，"支撑段竖向速度为 0"的假设不成立，上线前要实测。
- ESKF 仍然要站着启动。
- 标准 Bumi **没有相机 IMU**，所以在标准 Bumi 上门控不会生效。
  这个改动本身不会出问题，只是机器人上看不到效果。

### 3.2 GeoFlow 桥接卡片（方案 B：独立容器 + 桥接）

perception 镜像里不编译 GeoFlow。GeoFlow 跑在自己的容器里，卡片只负责订阅它发布的位姿，再转发到画布。

| 文件 | 内容 |
|---|---|
| `perception/plugins/geoflow_slam_contract.py` | 纯转换逻辑，不依赖 ROS，可以单测 |
| `perception/plugins/geoflow_slam.py` | 卡片本体，`topic_in: []`，输出 `/geoflow_slam/i_<hex>/state/odom` 和 `/status` |
| `perception/tests/test_geoflow_slam.py` | 28 个测试 |
| `perception/main.py`、`perception/config.yaml` | 注册插件，`plugins.geoflow_slam` |
| `perception/deploy/geoflow-slam.yml` | GeoFlow 容器的 compose 片段：host 网络、nvidia runtime、`ROS_DOMAIN_ID=42` |

**行为说明：**

- 接受 `nav_msgs/Odometry`，也接受 `motus.odom/1` 的 JSON 文本。
- GeoFlow 没起来时，卡片照常启动，状态显示 `waiting`。
- 全零协方差会输出成 `null`（表示未知），不会输出成 0（那等于说完全确定）。
- 已修的 bug：Bumi 腿式里程计是 `motus.odom/1`，但没有 `vendor.motus_slam` 块。
  现在会从 `stamp_ms` 补出 `stamp_ns`；不是 tracking 状态、或者没有时间戳的样本会被拒绝。

**通用性：** 没有新增话题、输入口和 config 字段，没有任何机器人相关的常数，
平台差异全部放在镜像里处理。

### 3.3 离线工具（`perception/tools/`，不需要 ROS）

| 工具 | 用途 |
|---|---|
| `geoflow_card_replay.py` | 直接读 rosbag2 的 sqlite3 `.db3` 文件，跨文件夹合并分卷，把某个话题喂给卡片转换逻辑，模拟 waiting/tracking 状态 |
| `geoflow_bag_visualize.py` | 用真实 IMU 数据跑 `GaitGate`，输出一个独立的 HTML：竖向比力、角速度、高度、轨迹 |
| `vo_offline_replay.py` | 两条路径对比：录包里的原生位姿 + IMU → ESKF + 门控，以及 GeoFlow 桥接转换。只做过合成数据冒烟测试，**还没在真实包上跑** |

---

## 4. Bumi 数据包

Windows 上的位置是 `C:\Users\17830\Documents\bumi数据`，共 7 个分卷、约 3 GB。在 Ubuntu 上请拷到 `~/data/bumi`。

- 包含三个包：`bag`（3 个分片）、`bag-main`（10 个）、`bag-resumed`（12 个），都是 sqlite3 格式。
- 7 个分卷各自解压到不同文件夹，**同一个包的分片散落在不同分卷里**，回放工具会按名字自动合并。
- 有用的话题：

| 话题 | 类型 | 备注 |
|---|---|---|
| `/ubuntu/camera/color`、`/ubuntu/camera/depth` | 压缩图像 | 时间戳可能是发布时间，不是采集时间，需要确认 |
| `/ubuntu/state/imu` | JSON | 机身 IMU，含四元数、`angular_vel`、`linear_acc`，约 15 Hz |
| `/ubuntu/state/imu_calibrated` | `motus.imu/1` | 带相机外参，可以喂给 ESKF |
| `/rgbd_11cc3096ddd3/visual` | `nav_msgs/Odometry` | 原生 RTAB 位姿，124 条 |
| `/rgbd_odometry/i_.../state/odom` | `motus.odom/1` | 卡片输出，1516 条 |
| `/ubuntu/bumi_leg_odometry/state/odom` | `motus.odom/1` | 腿式里程计，1580 条 |
| `/ubuntu/state/odom` | `motus.odom/1` | **`pose` 为 null**，只有遥测，卡片会正确拒绝 |

**已有结果：**

- 卡片转换：Odometry 话题 114 条中有 114 条转成 tracking，腿式里程计 1580 条全部通过，VO 输出 1516 条全部通过。
- 步态门控（`bag`，80.5 秒）：识别出 16 个支撑段、14 次冲击。
  支撑段内竖向标准差 0.073 m/s²，非支撑段 0.663 m/s²，说明检测是有效的。
  但**支撑段只占 3.9% 的时间**，阈值 `_QUIET_DEVIATIONS = 1.0` 偏保守，可以调。

---

## 5. Ubuntu 环境准备

```bash
git clone --branch sim-replay https://github.com/moqilin417-ops/phanthymotus.git ~/work/phanthymotus
cp -r "/media/$USER/<Windows盘>/Users/17830/Documents/bumi数据" ~/data/bumi

# 先确认这些
lsb_release -a; nvidia-smi; ls /opt/ros; df -h ~; python3 --version
```

硬件：RTX 4060 Laptop 8 GB 显存、32 GB 内存、16 线程。

不依赖 ROS 的测试可以直接跑（需要 numpy 和 pytest）：

```bash
cd ~/work/phanthymotus/perception
python3 -m pytest tests/test_rgbd_gait_gate.py tests/test_geoflow_slam.py -q
python3 tools/geoflow_card_replay.py --root ~/data/bumi --bag bag --list
python3 tools/geoflow_bag_visualize.py --root ~/data/bumi --bag bag --out ~/data/bumi/gait.html
```

在 Linux 上不需要 Windows 那个 `MSYS_NO_PATHCONV=1` 前缀。

---

## 6. 下一步（按顺序）

1. **跑 `vo_offline_replay.py` 处理真实数据**：
   `--root ~/data/bumi --bag bag --out ~/data/bumi/vo_offline.html --json-out ~/data/bumi/vo_offline.json`。
   如果融合路径一直停在 `initializing`，说明录包开头机器人就在动，这本身就是结论，**不要为了凑结果去改数据**。
2. **安装 ROS 2 Humble 和 `ros-humble-rtabmap-ros`**（用 apt 装）。
   用 `ros2 bag play` 播放 Bumi 包，在本机真正跑起原生 RTAB-Map 的 `rgbd_odometry`。
   注意：`perception/Dockerfile.jetson` 是 aarch64 + L4T 的，**在 x86 上用不了**，需要另外写 `Dockerfile.sim`，或者直接在主机上跑。
3. **在 x86 + CUDA 上编译 GeoFlow-SLAM**，接上桥接卡，两路一起录 `state/odom`，用可视化工具对比。
   这一步风险最大，上游可能只在 Jetson 上测试过。
4. （可选）调整 `_QUIET_DEVIATIONS`，把支撑覆盖率提高到接近真实步态，再出一版对比图。
5. （可选）加斜坡保护：只有最近几次支撑的高度级别一致时，才允许做竖向零速更新。

---

## 7. 注意事项

- `vo-bipedal-tuning` 分支跟踪的是 `origin/pr-371`（上游 PR 线）。**不要把实验代码推到那里。**
- Windows 仓库里还有一个 `stash@{0}`，是早期的 GeoFlow 改动，没有推到任何远端，不需要可以不管。
- 部署时不要把 Bumi 机身的 `data/json` IMU 接到 `sensor/imu` 口。
  它会让 ESKF 被创建出来，然后不断失败、重建 segment。
- 第一次上机器人测试时，**不要把 GeoFlow 的输出接给导航或建图**，先确认 `waiting` 能变成 `tracking`，并且静止时读数稳定。
