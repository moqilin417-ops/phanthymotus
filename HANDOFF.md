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
| `vo_offline_replay.py` | 两条路径对比：录包里的原生位姿 + IMU → ESKF + 门控，以及 GeoFlow 桥接转换。已在真实包上跑过，结果见第 8 节 |

---

## 4. Bumi 数据包

Windows 上的位置是 `C:\Users\17830\Documents\bumi数据`，共 7 个分卷、约 3 GB。
本机原始数据在 `~/bumi数据`；`~/data/bumi/<bag>/` 里是用符号链接合并好的、可以直接播放的包（不占额外空间）。

- 包含三个包：`bag`（3 个分片）、`bag-main`（10 个）、`bag-resumed`（12 个），都是 sqlite3 格式。
- 7 个分卷各自解压到不同文件夹，**同一个包的分片散落在不同分卷里**，回放工具会按名字自动合并。
- 有用的话题：

| 话题 | 类型 | 备注 |
|---|---|---|
| `/ubuntu/camera/color`、`/ubuntu/camera/depth` | 压缩图像，约 20 Hz | **已确认是采集时间**（比录包接收时间早约 119 ms）。彩色是 JPEG；深度是裸 zlib 的 16UC1，单位 1 mm，已对齐到彩色光学坐标系 |
| `/ubuntu/odometry_input/info` | `CameraInfo` | 内参 fx 603.86、fy 603.58、cx 324.98、cy 250.25，D 全为 0 |
| `/ubuntu/odometry_input/camera_meta` | JSON | `depth_scale` = 0.001 |
| `/ubuntu/state/imu` | JSON | 机身 IMU，含四元数、`angular_vel`、`linear_acc`，约 15 Hz |
| `/ubuntu/state/imu_calibrated` | `motus.imu/1` | 带相机外参，可以喂给 ESKF |
| `/rgbd_11cc3096ddd3/visual` | `nav_msgs/Odometry` | 原生 RTAB 位姿，124 条，**只有约 3 Hz**。`bag-main` 和 `bag-resumed` 每次重启都会换一个 `rgbd_<hex>` |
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

1. ~~跑 `vo_offline_replay.py` 处理真实数据~~ 已完成，见第 8 节。
2. ~~在本机跑原生 RTAB-Map~~ 已完成，见第 8、9 节。**不要用 apt 的 `ros-humble-rtabmap-ros`**，它没有本仓库的补丁。
3. **查清 ESKF 为什么初始化不了**：录包开头机器人基本静止，但卡片在 5 秒后退回纯视觉模式（`ESKF awaits low-motion initialization`），所以门控还没真正生效过。
4. **把本机输出和录包里的卡片输出换到同一坐标系再比较**：录包输出的是机身坐标 `base_link`，本机输出的是相机光学坐标。
   本机 30 秒累计路径 1.9 m，录包同期只有 0.25 m，需要查清是逐帧抖动还是坐标系差异。
5. **在 x86 + CUDA 上编译 GeoFlow-SLAM**，接上桥接卡，两路一起对比。这一步风险最大，上游可能只在 Jetson 上测试过。
6. （可选）调整 `_QUIET_DEVIATIONS`，提高支撑段覆盖率。
7. （可选）加斜坡保护：只有最近几次支撑的高度级别一致时，才允许做竖向零速更新。

---

## 7. 注意事项

- `vo-bipedal-tuning` 分支跟踪的是 `origin/pr-371`（上游 PR 线）。**不要把实验代码推到那里。**
- Windows 仓库里还有一个 `stash@{0}`，是早期的 GeoFlow 改动，没有推到任何远端，不需要可以不管。
- 部署时不要把 Bumi 机身的 `data/json` IMU 接到 `sensor/imu` 口。
  它会让 ESKF 被创建出来，然后不断失败、重建 segment。
- 第一次上机器人测试时，**不要把 GeoFlow 的输出接给导航或建图**，先确认 `waiting` 能变成 `tracking`，并且静止时读数稳定。

---

## 8. 2026-12-03 Ubuntu 会话结果

### 8.1 离线回放（`vo_offline_replay.py`）

融合路径原来一直是 0/124 tracking。**原因是回放工具有两个 bug，不是因为机器人在动：**

1. 帧按纯时间戳顺序喂入时，每一帧之后都还没有 IMU 样本，`_initialize` 每次都停在"需要帧之后至少有一个 IMU 样本"这一检查。
   已改成和运行时 `CaptureObservations` 一样：先等 IMU 覆盖这一帧（最多宽限 150 ms）再喂。
2. 没有把实测的视觉结果周期传给 `fusion.result_period_ns`，帧静默阈值退回默认的 500 ms，3 Hz 下正常的帧间隔就会重置跟踪证据。

最后 10 帧是 RTAB 的丢失标记（协方差 9999、四元数为零），现在按运行时 `_visual` 的做法当作"没有视觉"处理。

修复后的结果：`bag` 81/124 tracking，`bag-main` 16/185，`bag-resumed` 41/76，最后都是 `lost`。
关掉门控结果完全一样，所以 `lost` 与门控无关，原因是 3 Hz 视觉加上偶发超过 0.5 s 的空档。
门控在这段数据里一次竖向零速更新都没做，因为还没走过一步。

### 8.2 本机环境的坑（已处理）

| 问题 | 处理 |
|---|---|
| 系统 OpenCV 4.5 的 `.so` 和头文件被删了（dpkg 仍显示已安装），apt 的 `cv_bridge` 加载失败 | 已执行 `sudo bash perception/sim/00_system_fix.sh`，重装了这些包 |
| `/usr/local/lib/cmake/opencv4` 是 4.13 的残留配置，没有对应的库 | `env.sh` 固定 `OpenCV_DIR` 指向系统 4.5 |
| `~/.bashrc` source 了 `~/下载/vision_opencv`（链接的是已删除的 4.13）和两个 Radar 工作区 | 所有 sim 脚本都通过 `env.sh` 进入干净环境 |
| GitHub 的 git partial clone 一直卡住 | `SIM_CORE_VIA=tarball bash 01_fetch.sh` 改为 codeload 单文件下载 |

### 8.3 原生编译（`perception/sim/`）

`01_fetch.sh` → `02_build.sh` → `03_verify.sh`，固定的 commit、11 个补丁的顺序、CMake 选项都和 `Dockerfile.jetson` 一致。
产物只装在 `~/work/native_x86`。编译约 6 分钟，`03_verify.sh` 全部通过。
另有 3 个原生 C++ 测试（`verified_leaf`、`wall_alignment`、`visual_recovery`）需要录制好的地图数据库，仓库里没有，只验证了能编译。

## 9. 本机回放真实卡片 + rviz2

```bash
cd ~/work/phanthymotus
bash perception/sim/live.sh ~/data/bumi/bag                  # 卡片 + 原生 RTAB-Map + rviz2 + 回放
bash perception/sim/live.sh ~/data/bumi/bag-main --rate 0.5 --start 60 --duration 40
```

- **不能用 `ros2 bag play`**：卡片用主机当前时间判断帧有没有过期（超过 1 s 就算过期）。
  `replay_now.py` 给所有采集时间戳统一加同一个偏移，相对时序完全不变。卡片和原生代码都没改。
- **启动参数从录包里读**：`make_start_args.py` 读出内参、深度单位和机身外参，并用卡片自己的 `validate_start_inputs` 校验过。
- **rviz2 显示内容**：卡片轨迹（橙）、原生轨迹（蓝）、当前位姿、彩色图，以及两层地图：
  - **原生 F2M 局部地图**：RTAB-Map 跟踪时用的特征点，绿色表示当前帧匹配上的点。
  - **稠密图**：用卡片位姿把深度关键帧反投影后累积起来。没有回环，只用来直观判断位姿好不好；墙面重影说明位姿在漂。
- **输出**：结果写到 `~/data/bumi/<bag>.live.jsonl`，原生日志写到 `.estimator.log`（会在卡片删除临时目录之前拷出来）。

**`bag` 前 30 秒的结果：**

- 播放开始后约 2 s 进入 tracking，一直持续到回放结束。
- 本机原生输出约 21 Hz，和相机同频；录包里机器人上的原生结果只有约 3 Hz。
- ESKF 一直没初始化，卡片以纯视觉模式运行，见第 6 节第 3 步。

## 10. 用三段录包在本机建一张图（2026-12-03）

"7 个包"是 7 个压缩分卷，内容其实是 3 段录包：`bag`、`bag-main`、`bag-resumed`，一共 25 个分片，录制时间 03:34 到 03:46。
`bag-main` 和 `bag-resumed` 之间有 39 秒没录到。

```bash
. perception/sim/env.sh
python3 perception/sim/map_bags.py --name bumi_all_leg \
    --bags ~/data/bumi/bag ~/data/bumi/bag-main ~/data/bumi/bag-resumed
python3 perception/sim/show_saved_map.py --map ~/data/bumi/maps/maps/<id>/revisions/1/0.db &
rviz2 -d perception/sim/saved_map.rviz
```

**建图方式：** 和机器人一样，在一个进程里串起 3 张真实卡片，代码不改：

1. `pointcloud`：从深度图生成点云。
2. `rgbd_odometry`：输入彩色、深度、相机 IMU、**腿式里程计**。
3. `pointcloud_slam`：建图。

需要注意：

- 点云要在本机从深度图重新生成，不能用录包里的点云。建图卡会检查点云和位姿是否来自同一个进程（`clock_id`、父观测）。
- 地图库默认路径是 `/models/pointcloud_slam`，`map_bags.py` 在运行时把它改到 `~/data/bumi/maps`。

**必须接腿式里程计，并声明 `vendor.body_mount`。** 第一次跑时这两样都没接，三段录包放完只有 5 个图节点，
建图卡一直报 `numeric pose is required`。
机器人当时 VO 卡接了 4 路输入：腿式里程计经过 `external_odometry_fusion` 融合后，输出的 `rgbd_body_*` 位姿在视觉短暂跟丢时仍然连续。

**结果（`bumi_all_leg`）：**

- 只有 1 个分段：414 个图节点、161 万个点、范围 25 × 28 m。
- 共有 194 条回环（`Link.type=1`）和 190 条邻近链接。
- 作为对比，机器人的 `3f` 有 135 个节点，只有 2 条回环。

回环多了很多，说明三段数据确实回到了同一片区域。但还没有逐条核实哪些是真回环、哪些是误匹配。
PLY 文件在 `~/data/bumi/map-bumi_all_leg.ply`。

### 10.1 地图分成上下两层：原因和对策

**测量结果：** 按时间顺序看节点高度，前一半 z 中位数在 0 附近，`bag-main` 后段到 `bag-resumed` 一路升到 +5～6 m。
单个节点之间的高度跳变最大约 0.3 m，出现在 t≈600 s 附近。
相机离地高度的中位数是 0.64 m，比较稳定，说明这其实是**同一层地面**，被竖向漂移抬高了 6 m。
回环把漂上去的后半段又粘回前半段，看起来就像"第一层末端接到第二层起点"。

**原因：**

- 腿式里程计自身的 z 基本不漂：三段分别只变化 0.02、0.08、0.24 m。所以漂移来自视觉 VO 的 z 和 pitch。
- 仓库里已经有专门修正这个问题的 `GroundHeight`（建图时用地面估计高度修正），但它从来没启用过：
  它要求融合位姿带 `body_gravity_stamp_ns`，也就是在 planar 模型下，腿式里程计要带 `vendor.body_gravity`。
- 录包里的腿式里程计既没有 `motion_model: planar`，也没有 `body_gravity`。机器人当时的 4693 帧卡片输出里，gravity 戳的数量也是 0。
  **这个问题在机器人上同样存在**，不是本机回放引入的。

**对策（按推荐顺序）：**

1. **从源头修（推荐）**：Bumi 腿式里程计驱动多发两个字段：`motion_model: "planar"`，以及 `vendor.body_gravity`
   （机身坐标系下的 up 向量，加上 `stamp_ns`、`frame_id`、`variance_bound_rad2`）。
   机身 IMU `/ubuntu/state/imu` 已经有四元数，可以直接换算出 up 向量。
   加上之后，已有的 `GroundHeight` 修正会自动生效，卡片不需要改。
   可以先在本机验证：回放时给录包里的腿式里程计补上这两个字段。其中 gravity 来自录包实测，planar 是一个假设。
2. **只做平面图**：RTAB-Map 的 `Reg/Force3DoF=true` 可以把地图约束成 x/y/yaw。
   这样最稳，但走不了坡和楼梯；而且卡片的 `native_parameters` 白名单里没有这个参数。
3. **事后压平**：建完图后，把节点的 z 约束到腿式里程计的 z，再重新优化。不影响在线流程，但只是补救。

## 11. 建图实时可视化

```bash
bash perception/sim/live_mapping.sh bumi_live                                  # 三段录包 + rviz2
bash perception/sim/live_mapping.sh test --bags ~/data/bumi/bag-main --duration 60
```

rviz2（`mapping.rviz`）里会实时显示：

- 卡片自己的建图预览 `/pointcloud_slam/map`（约 1 Hz，和画布显示的是同一份数据），**按高度着色**，竖向漂移一出现就能看到。
- 原生 `mapGraph` 的优化轨迹（白线）。
- 回环（红线）和邻近链接（蓝线）。
- 最新建图位姿（箭头）。

转换节点是 `view_mapping.py`，只读，不往卡片发任何东西。

### 10.2 上飘的真正原因与解决（更正 10.1）

10.1 里说"是同一层地面被竖向漂移抬高"，这个现象描述没错，但对原因的判断不完整。逐段分析后结论如下：

- **是姿态漂移，不只是高度漂移。** 爬升量和水平路程的相关系数是 0.975，而且跟朝向有关：
  往 −90° 方向走每米升 16 cm，往 +90° 方向走略降。这说明地图坐标系在俯仰/横滚上慢慢倾斜了。
  按 30 s 窗口拟合地面，第二段末尾倾斜已经有 3～6°，第三段最多到 9°。
  机器人自己的卡片输出在第三段同样从 +0.1 m 爬到 +4.8 m，所以这不是回放引入的问题。
- **`GroundHeight` 只修高度。** 原生代码里只改 `data()[11]`，也就是 z 平移，所以修不掉姿态倾斜。
  另外录包里的腿式里程计没有 planar 和 body_gravity 字段，它原本也启用不了。
- **录包之间的 40 s 空档。** 腿式里程计在空档前后是同一个分段，机器人只移动了 8 cm，但原地转了 51°。
  相机前后看到的是完全不同的画面（白板和桌子 → 门口和灭火器）。
  所以 `--split-at-gaps`（存盘后续建）第三段重定位一直失败：状态停在 `searching`，成功 0 次。整段第三段丢失，这个方案不可用。

**解决：平面场景下用 `--force-3dof`。** 回放时把 RTAB-Map 的 `Reg/Force3DoF=true`
追加到卡片自己生成的参数里，卡片代码不改。从数据库的 Info 表能确认它生效了。

```bash
python3 perception/sim/map_bags.py --name bumi_3dof --force-3dof --planar-gravity \
    --bags ~/data/bumi/bag ~/data/bumi/bag-main ~/data/bumi/bag-resumed
```

结果（`bumi_3dof`，地图 id `281c1333…`）：

- 1 个分段，407 个图节点，跨度 716 s，三段录包全部进图。
- 218 条回环，160 万个点，水平范围 31.6 × 26.8 m。
- 节点高度和俯仰、横滚全部为 0。
- 拟合地面倾斜：前两段 0.34°，第三段 0.11°，两部分地面高度一致（中位数都是 −0.47 m）。
- 点云高度分布：地面约 −0.5 m，天花板约 3 m；高于 3 m 的点只占 0.1%，是零星离群点，没有第二层。

代价是只能建平面场景，坡道和楼梯走不了。上机器人要用的话，需要把 `Reg/Force3DoF` 加进卡片的
`native_parameters` 白名单，这是卡片改动，要单独评审。

其他新增：

- `mapping.rviz` 的视角改成跟随机器人。
- 实时可视化增加了真彩色地图层：按节点采集时间戳匹配彩色和深度图，并用最新的优化位姿重建。
- `map_bags.py` 发现已有回放或建图在运行时会拒绝启动。之前两套同时跑，结果全乱了。

### 10.3 航向偏差：录包空档与回放修正（2026-12-03 晚）

**53° 整体偏转：** 用 3DoF 建图时，第三段整体偏了 53.4°。
机身 IMU 和腿式里程计都测到，录包间的 40 s 空档里机器人原地转了 51°（−50.7° → −101.8°）。
但融合后的航向在空档前后几乎没变（27.5° → 27.6°）。

- 原因：这 40 s 里录包没有任何消息，机器人日志里也只有开头几秒视觉匹配失败的记录。
  融合器只接受相邻样本间隔 ≤1.5 s 的腿式里程计增量（`_MAX_INTERVAL_NS`），40 s 的空档被丢弃了。

**修正：`map_bags.py --bridge-gaps`（卡片代码未改）**

1. 三段录包放在一条共享的真实时间轴上，空档保持原长。
2. 跳过 `bag` 和 `bag-main` 之间 12 s 的重叠（以前这 12 s 放了两遍）。
3. `bridge_gap.py` 补空档：只在空档两侧属于同一个腿式里程计分段时才做。
   - 首尾两个位姿都是实测值，中间按原频率插值 744 个样本（位置线性插值，旋转 slerp）。
   - 每个插值样本都标记 `reason = "replay gap bridge (interpolated)"`。
4. 落后时间轴超过 0.5 s 的消息直接丢弃，回放会追上进度。之前第二段一直落后 7 s，卡片判定帧过期，导致 VO 跟丢。

**结果（`bumi_bridged3`，地图 id `ca112201…`）：**

- 一个分段，724 s 全部进图，414 个图节点，234 个回环。
- 以机身 IMU 航向为基准对比：0–480 s 内，里程计偏差 1–3.5°，优化后的地图偏差 0.9–2.6°。

**仍存在的问题：**

- 600–720 s 这段，里程计与 IMU 只差 2.1°，优化后的地图却差 18°；480–600 s 也差 10–14°。
  结论：是**错误的视觉回环**把地图拧偏了，里程计和 IMU 是对的。
  办公室里有很多外观相似的桌椅。目前地图优化里没有任何 IMU 航向约束。
- `bumi_bridged2` 用完全相同的输入，第三段开始 40 s 后就不再增加节点了；`bumi_bridged3` 却能跑完全程。
  这说明实时建图对时序比较敏感，我没能复现那次停滞，原因不明。

**下一步待定：** 把 IMU 航向放进地图优化，拒绝和实测航向矛盾的回环。
这需要改建图卡调用 RTAB-Map 的方式，需要评审。
用 `map_bags.py --keep-logs` 可以保留原生 `rtabmap.log`，否则地图保存后它会被删掉。

### 10.4 卡片改动：有可信 IMU 姿态时，航向由腿式里程计决定（已改卡片）

**10.3 的结论要更正。** 逐条检查地图里的链接，和 IMU 的相对航向对比：

- 回环 234 条，航向误差中位数 0.4°，没有一条超过 5°。所以**回环没有问题**。
- 出问题的是融合里程计：机器人快速转身时（1 s 内转 30～40°），融合输出比 IMU 多转或少转 5～9°。
  同一时刻腿式里程计和 IMU 只差 0.1°。

**原因（`external_odometry_fusion.py`）：**

1. 每次视觉修正都会改航向。`_planar_visual_update` 里航向那一项的增益最大到 0.8，每次最多改约 2.9°。
2. 运动学习器会根据视觉来"学"腿式里程计的航向偏差。学到之后，它会把视觉的转角加到后续每一步腿式里程计上，这是第二条泄漏路径。

**改动：** 新增 `_imu_heading()`，以下条件同时满足时才生效：腿式里程计声明为 planar，带有 `body_gravity`，帧名一致，时间差 ≤50 ms，并且误差上限 ≤`_HEADING_HOLD_VARIANCE`（0.01 rad²）。生效时：

- 视觉只修正水平位置，不改航向（航向增益置 0，只有视觉增量的分支里也去掉转角）。
- 学习器把这些区间当作固定姿态，不再拟合航向偏差，但仍然学习平移尺度（有测试覆盖）。
- 没有 IMU，或者 IMU 误差声明很大时，行为和原来完全一样。

**测试：**

- 新增 5 个测试，融合相关的 313 个测试全部通过。
- 原有测试 `test_planar_output_uses_only_capture_matched_body_gravity` 没改，照样通过：它用的 IMU 误差上限是 0.9 rad²，按新规则不会接管航向。
- `test_rgbd_mount_replay_review.py` 有 4 个失败，用 HEAD 原版代码跑也一样失败，说明是原本就有的问题。

**实测（`bumi_imuyaw`）：** 在地图覆盖到的 0–469 s 内，融合里程计相对 IMU 的偏差不超过 2.5°（改前最大 3.9°），地图偏差不超过 1.2°。

**没解决的问题：** 这张图在 469 s 停止增长，第三段没建完。

- 原生日志显示：第 560 次更新之后节点数一直停在 189，但 RTAB-Map 照常处理到第 838 次，只是 `Maps update=0`。
- 停止那一刻里程计还在走（9 s 内移动了 3.5 m），所以不是输入的问题。
- 日志里大量出现 ICP "Not enough correspondences"，还有一条 "corridor-like, complexity too low"，
  所以怀疑是建图卡的扫描配准或 `VisualRecovery` 在拦截新节点。原生代码里没有打印明确的原因。
- 改卡片前，`bumi_bridged2` 用原代码也出现过同样的停滞，`bumi_bridged3` 用同样的输入却没有。
  所以这不是航向改动引入的，是本来就有、时有时无的问题。

**ESKF 和步态门控（未改动）：** 实测 Bumi 的 IMU 满足 ESKF 的初始化门槛：

- 每个 1.5 s 窗口至少有 22 个样本（要求 20 个），74% 的窗口里没有超过 100 ms 的间隔。
- 三段开头分别静止 27.6 s、10.7 s、19.6 s，静止期间视觉抖动全部在门槛以内。

但实时卡片 5 s 后仍然会退回纯视觉。具体是哪一条检查导致的还没查出来，所以没有改门控和阈值。

### 10.5 步态门控为什么不生效：ESKF 在实时卡片里没启动（已修回放，卡片未改）

**结论：不是 Bumi 的 IMU 太慢，也不是任何阈值。** 逐条追踪 `ShortTermFusion._initialize`：

- 实时卡片给 ESKF 的首段启动预算只有 5 秒（`_check_fusion` 里 `elapsed >= 5.`）。
- 本机回放时，卡片先启动、数据晚 3 秒才来，前 5 秒里只收到 4 帧，`_initialize` 三次都停在
  `len(self.warmup) < 3` 这一行（第 483 行），5 秒一到就退回纯视觉，之后不再喂 ESKF。
- 作为对照：先让数据流跑起来再启动卡片，`_initialize` 第 541 行返回 True，模式 `eskf_depth`，融合正常跟踪。

**修法（只改回放工具，卡片未改）：** `replay_now.py --start-file` 会在加载完录包后等一个信号文件再开始发送；
`map_bags.py` 创建 VO 卡片会话后立即写这个信号，帧在会话开始后约 0.05 s 就到。

**实测：** 修好后建图流程里 VO 一直是 `eskf_depth`。在 `bag-main` 走路的 90 秒里，
步态门控识别出 39 次冲击、做了 920 次竖向零速更新，说明门控本身工作正常，之前只是 ESKF 没起来。

### 10.6 地图中途停止加节点：VO 分段重启后原生重定位一直失败（已改卡片）

**现象：** 地图在 469 s 后不再新增节点，但原生继续处理到 724 s；保存的统计里
`native_recovery.state = "searching"`、`relocalizations = 0`。

**根因：**

- VO 卡片每次丢失跟踪并重启，都会换一个新的分段 ID（新的坐标原点）。
  建图卡把这个新原点作为 `MOTUSCG1` 的 origin 发给原生端。
- 原生 `VisualRecovery` 判定坐标原点变了，就进入 Searching，用 ICP 在旧图里重定位。
  办公楼走廊场景结构简单，重定位一直失败（日志里反复出现 `ICP ... too low complexity`，
  还有大量 `Not enough correspondences`）。
- Searching 期间 `VisualRecovery::process` 直接返回 false，`RtabMap::process` 根本不会被调用，
  所以之后每一帧都被丢掉，地图不再增长。`bumi_bridged2`、`bumi_imuyaw` 都停在这里。

**卡片修复（`pointcloud_slam_ros.py`）：**

- `_native_info` 记录进入 Searching 的时刻（`searching_since`），离开 Searching 就清除。
- 工作线程发现 Searching 持续超过 `_SEARCHING_ROTATE_S = 5` 秒，就结束当前原生分段
  （保留已建好的节点），用新的坐标原点开一个新分段。地图保存时按多分段保存，
  `relation_to_previous` 仍是 `unknown_separate_origin`，不会把新分段拼到错误的位置。
- 同一段上游 ID 再次出现时，新分段 ID 自动加后缀（`unique_segment_id`），不会冲突。
- 新增测试 `tests/test_pointcloud_slam_segment_rotation.py`（4 个），相关 223 个测试全部通过。

这样重定位能成功时仍然无缝续建；失败时也不会把后面的数据全部丢掉。

### 10.7 全套修复后的完整建图结果（`bumi_final`，地图 id `bfdc9096…`）

运行：`map_bags.py --keep-logs --bridge-gaps --force-3dof --planar-gravity`，三段录包。

- VO 全程 `eskf_depth`，ESKF 正常启动。
- 512 s 时原生重定位连续失败 5 s，卡片触发 10.6 的分段切换：
  日志里有一条 `native relocalization searching for 5 s; finalizing segment ... and starting a new one`。
- 结果两张分段都完整保存：
  - 分段 0：512 s，222 个图节点，216 个回环，93 万点，范围 24.7 × 22.2 m。
  - 分段 1：206 s，169 个图节点，8 个回环，61 万点，范围 24.5 × 27.9 m。
  - 两段的地面都平：倾斜 0.11° / 0.07°，地面高度中位数 −0.47 / −0.48 m。
- 和修改前对比：修改前 469 s 之后节点数不再增长，后 250 秒的数据全部丢失；现在全部保留了。

**两张分段不能自动拼成一张：** 分段 1 的坐标原点是独立的，重定位失败意味着无法确定它在分段 0 里的位置。
这是扫描建图在没有回环约束时的固有限制，不是 bug。要拼起来只能靠重新定位（视觉或扫描），或者事后再做多段配准。

**仍然存在的问题（已量化）：** 分段内部自洽（回环与 IMU 的航向差中位 0.5～1°，最大 3.3°），
但地图整体形状相对机身 IMU 的长程航向会漂：

- 分段 0 末尾（500–512 s）比 IMU 多转约 24°；同一时刻融合里程计也偏了 24°，
  说明是腿式里程计在那一段的航向本身偏了，不是优化造成的。
- 分段 1 末尾地图比 IMU 偏 36°，而里程计只偏 5.6°，这一部分是地图优化造成的形变。

根因是扫描建图没有全局航向先验。RTAB-Map 的图优化器（TORO）在日志里明确警告
不支持 prior/gravity 链接。要根治，需要给地图优化加入 IMU 航向约束（更大的原生改动，需要单独评审）。

PLY 导出：`~/data/bumi/map-final-seg0.ply`、`map-final-seg1.ply`。

### 10.8 本轮卡片改动清单

- `plugins/external_odometry_fusion.py`：可信 IMU 姿态时航向由腿式里程计决定（10.4）。
- `plugins/pointcloud_slam_ros.py`：原生重定位失败 5 s 后结束当前分段、开新分段（10.6）。
- `tests/test_external_odometry_fusion.py`：+5 个测试。
- `tests/test_pointcloud_slam_segment_rotation.py`：+4 个测试。
- 回放工具（`perception/sim/`）：`--start-file` 修复 ESKF 启动时序（10.5）。
- 以上改动**都还没有提交**。

### 10.9 地面看起来呈圆弧状：相机安装俯仰没有标定

**现象：** 地图地面不是平的，点云在不同位置高低起伏，侧面看像拱形/圆弧。

**量化（只看地面点，每帧近处 4 m 内）：**

- 在本机 `bumi_final` 的地图坐标系下，每帧地面的倾角中位 **10.1°**（p90 11.3°）。
- 机器人自己保存的 `map-3f` 同样是 **10.2°**（p90 19.3°），方向一致（沿机身前方抬升）。
  **所以这不是回放引入的问题，是机器人相机安装俯仰没有标定。**
- 在同一帧里，1 m 到 3 m 处的地面高度差只有 −0.2°（局部是平面），说明不是地面本身不平，
  而是每帧的整块点云被统一倾斜了约 10°。

**为什么看起来像圆弧：** 3DoF 把机身的 z/俯仰/横滚固定为 0，每帧点云按"机身水平"铺进地图，
但点云本身带着 10° 的倾角，而倾角方向随机器人朝向旋转。于是地面沿着机器人走过的方向起伏，
拼起来就是拱形/圆弧。3DoF 解决了"往上飘"，代价就是这些倾角不会被姿态吸收。

**验证性修复：** 在回放层面对 `/ubuntu/camera/rgbd/body_mount` 的矩阵左乘机身 y 轴旋转
（`replay_now.py --mount-pitch-deg`，`map_bags.py` 透传）：

| 校正角 | 地图坐标系下地面倾角中位 | p90 |
|---|---|---|
| 0°（原始） | 10.1° | 11.3° |
| 6° | 5.8° | 8.2° |
| 10.2° | 4.3° | 9.4° |
| 14.5° | 4.5° | 12.7° |

校正 10.2° 能把倾角降到 4.3°，剩下的约 4° 是走路时真实机身姿态变化（3DoF 压掉了）和长程形变。

**结论：** 要根治需要在机器人上做相机安装标定（至少俯仰，可能还有横滚），把标定值写进驱动
发布的 `body_mount`。校正角度不是靠猜：用静止站立时的地面点拟合平面即可。

### 10.10 相机安装标定：直接用录包做（`calibrate_mount.py`）

**原理：** 静止时深度图拟合出的地面法向 = 相机坐标系下的"上"；机身 IMU 四元数给出"上"在机身坐标系里的方向。
两者一配对，相机到机身的旋转就确定了，不用猜角度。

```bash
python3 perception/sim/calibrate_mount.py --bag ~/data/bumi/bag --bag ~/data/bumi/bag-main \
    --bag ~/data/bumi/bag-resumed --out ~/data/bumi/mount.json
```

**结果：三段录包独立标定，互相吻合（最大差 0.74°）：**

| 录包 | 静止帧 | 地面拟合残差 | 安装偏差 |
|---|---|---|---|
| bag | 84 | 2.0 cm | 10.47° |
| bag-main | 211 | 2.0 cm | 10.07° |
| bag-resumed | 107 | 2.0 cm | 10.21° |

应用方式：`replay_now.py --mount-rotation`（`map_bags.py` 同名参数透传），
回放时用标定矩阵替换 `body_mount` 消息里的矩阵。本机 3DoF 短测：地图坐标系下地面倾角 10.1° → **3.7°**。

上机器人时要根治，需要驱动发布的 `body_mount` 带上这个标定旋转。

### 10.11 不用 3DoF 的方案：原生 GroundHeight（6DoF）

仓库原生代码本来就有地面高度修正 `VisualRecovery::GroundHeight`，启用条件是：

- `RGBD/NeighborLinkRefining=false`（`map_bags.py --ground-height` 在回放时覆盖），
- 腿式里程计带 IMU 重力（`--planar-gravity` 提供），
- 不强制 3DoF。

完整三段录包实测（`bumi_gh`）：

| 指标 | 3DoF + 标定（`bumi_final2`） | 6DoF + GroundHeight + 标定（`bumi_gh`） |
|---|---|---|
| 分段数 | 1 | 1 |
| 时长 | 724 s | 724 s |
| 图节点 | 416 | 405 |
| 节点 z 范围 | 0（3DoF 固定） | **1.34 m**（后 6 分钟往负方向漂约 0.8 m） |
| 地面倾角中位 | **3.4°** | 3.9° |
| 地面高度离散度 | **0.30 m** | **1.00 m** |
| 点数 / 范围 | 166 万 / 25 × 26 × 4.7 m | 161 万 / 32 × 29 × 6.4 m |
| 回环 | 230 | 220 |

结论：在平地场景里，**3DoF + 标定外参**目前更稳；GroundHeight 方向可行，但一次完整运行还压不住 z（12 分钟内约 0.8 m），
需要更多调参或更强的约束才能替代 3DoF。斜坡/多层场景仍以 GroundHeight 为方向。

最终推荐（平地）：`bumi_final2`，PLY 在 `~/data/bumi/map-bumi_final2.ply`。
6DoF 对比图在 `~/data/bumi/map-bumi_gh.ply`。

### 10.12 暂停时的状态（下次从这里继续）

**当前未提交的改动：**

- `perception/plugins/external_odometry_fusion.py`：有可信 IMU 姿态时航向由腿式里程计决定（10.4）。
- `perception/plugins/pointcloud_slam_ros.py`：原生重定位连续失败 5 s 后切换新分段（10.6）。
- `perception/tests/test_external_odometry_fusion.py`（+5）、`tests/test_pointcloud_slam_segment_rotation.py`（新，4 个）。
- `perception/sim/` 新目录：回放/建图/可视化/标定工具，以及地图结果说明。
- `HANDOFF.md` 第 10 节。

**已完成、可用的结果：**

- 标定：`~/data/bumi/mount.json`，三段录包独立标定互相差 0.74°。
- 推荐配置（平地）：3DoF + 标定外参，地图 `bumi_final2`（416 节点，z 恒 0，地面倾角 3.4°）。
- PLY：`~/data/bumi/map-bumi_final2.ply`、`map-bumi_gh.ply`、`map-bumi_final2-by-time.ply`。

**待办（用户目标）：整合所有改动，部署到 Bumi 上用卡片测试，建图可视化用着色版。**

已启动过一次只读审计（部署路径 / 机器人安全 / 实时彩色可视化 / 重力来源），用户要求暂停，任务已停止，没有产出结论。下次需要重新做这四项审计，重点：

1. 卡片如何在没有驱动改动的情况下拿到机身重力（RGB-D 卡已订阅 `imu_calibrated`，可在喂给融合前给腿式里程计附上 `vendor.body_gravity` 和 `motion_model: planar`）。
2. 机器人上实时彩色建图：`sim/view_mapping.py` 目前依赖回放导出的 start JSON；需要改成从 `/ubuntu/odometry_input/info`、`camera_meta`、`body_mount` 实时读内参与深度比例。
3. 部署方式：改了 `plugins/` 需要重新构建 perception 镜像；梳理 config 是否需要变。
4. 机器人安全：确认航向锁定和分段切换只在目标条件下触发。

上次会话结束时代码未提交，所有地图产物在 `~/data/bumi/`。

## 11. 部署整合（2026-12-04）

目标：把这一轮改动整理成可以直接打进 perception 镜像、在 Bumi 上通过卡片验证的形态。

### 11.1 新增的部署开关（全部默认关闭，关闭时行为与原来逐位一致）

| 配置 | 默认 | 作用 |
|---|---|---|
| `rgbd_odometry.planar_floor` | false | 卡片用相机 IMU 实测姿态，给腿式里程计补 `motion_model: planar` 和 `vendor.body_gravity`，不需要改驱动。平地测试专用 |
| `pointcloud_slam.flat_floor` | false | RTAB-Map `Reg/Force3DoF=true`，z/俯仰横滚固定为 0。平地测试专用 |

### 11.2 卡片内重力注入的实现要点

- `plugins/rgbd_imu.py`：新增 `ImuAttitude.attitude_for(stamp)`。有后一帧时按实测插值；没有时保持最近
  一次实测样本（≤100 ms），返回 `held=True`。不外推。
- `plugins/rgbd_external_input.py`：`planar_gravity()` 是纯函数，只在厂商没给时补齐，不覆盖已有声明；
  插值样本用 1e-4 rad² 的误差上限，保持样本用 5e-3 rad²，并把重力时间标记在对应的运动样本上。
- `plugins/rgbd_odometry.py`：把 `planar_floor` 放进卡片设置，构造外部流时传入 IMU 和开关。
- 开关放在 `calibration['planar_floor']`，不进入 `info` 返回的 `config` 快照，公开配置结构不变。
- 实测：开启后 `vendor.external_fusion.body_gravity_stamp_ns` 在 **472/472** 帧输出里都存在
  （未开启时为 0），说明融合确实采纳了卡片注入的重力。
- 端到端（`--planar-floor --flat-floor`，不走任何 sim 回放覆盖）：VO 全程 `eskf_depth`，
  门控 28 次冲击，原生参数里 `Reg/Force3DoF:true`，地图正常保存。

### 11.3 机器人上的彩色建图监控

`sim/view_mapping.py` 支持无回放直接运行：内参从 `/ubuntu/odometry_input/info`、深度比例从
`camera_meta`、安装矩阵从 `body_mount` 或 `--mount` 标定文件读取。`mapping.rviz` 默认同时显示两层：

- `/sim_view/map_cloud`：卡片原始预览，灰色（`--height-colour` 可改回高度着色）；
- `/sim_view/map_colour`：真彩色建图。

画布（网页）只能显示卡片预览端口，真彩色层只在 rviz 监控中可见。

### 11.4 测试

- 新增 `tests/test_rgbd_planar_gravity.py`（6 个）与 `tests/test_rgbd_imu.py` 中的 4 个姿态取值测试。
- 相关套件 220 个测试全部通过（IMU、外部输入、融合、外部视觉生命周期、步态门控、重力注入）。

### 11.5 文档

部署步骤、验证清单、回滚方式见 `perception/docs/bumi-deploy.md`。
所有改动仍未提交。

### 11.6 测试回归

- 改动涉及的 53 个测试文件全量运行：改动前后失败集合完全一致（14 个原本就失败，与本次无关）。
- 新增测试全部通过：重力注入 6 个、姿态取值 4 个、平地 3DoF 1 个、分段切换 4 个、融合航向 5 个。

### 11.7 画布可用性核查与平地默认值（2026-12-04）

只读审计结论（合成阶段逐文件核对）：

- **画布启动卡片**：链路已存在。`main.py` 把两张卡注册进 bundle 并上报 MCP；画布启动项目时对每张卡
  发 `start`，Core 收集 `camera_info` 和 SLAM 输入绑定。前提是：彩色/深度源卡声明了 `camera_info`、
  有 `sensor/pointcloud2` 来源、RGB-D 卡接了相机 IMU 和腿式里程计。
- **建图是第二步**：项目启动只让建图卡进入 `ready`；要在卡片上执行 `start_mapping` 并填地图名。
- **画布监控**：卡片的 `/pointcloud_slam/map`（`sensor/mapping`）和 `/pointcloud_slam/status`
  就是画布监控面板的数据源，不需要 rviz 或本地显示器。监控模式会为每个输出端口建面板。
- **真彩色层**：画布只显示卡片自带的预览端口，看不到真彩色；真彩色仍是 `sim/view_mapping.py`
  + rviz 的工具。要在画布上显示真彩色需要新增预览端口/格式，属于接口改动。

本次落地：

1. `config.yaml`：`rgbd_odometry.planar_floor: true`、`pointcloud_slam.flat_floor: true`
   （平地部署；坡道/楼梯/多层必须改回 false）。
2. `agent-core/web/js/monitor-dashboard.js`：卡片声明的输出格式在话题注册前就写入
   `topicDetails`，先开监控再启动项目也能用正确的建图渲染器。
3. `pointcloud_slam` 状态新增 `flat_floor` 字段，画布状态面板能直接看到开关是否生效。
4. 启动日志：RGB-D 卡打印 `planar_floor=...`，建图卡在开始建图时打印 `flat_floor=...`。
5. 新增 `tests/test_deployment_flat_floor.py`（5 个）：部署默认值为 true、建图参数带
   `Reg/Force3DoF`、四路输入启动时外部流收到 `planar_floor=True`、公开 configSchema 不变。

### 11.8 浏览器彩色建图与新手部署（2026-12-04）

- 新增 `perception/tools/mapping_web.py`：在机器人上运行的彩色建图网页服务，
  订阅地图图、相机图像和安装矩阵，重建真彩色点云，用 `http://<机器人IP>:8099`
  在任何浏览器查看（内联 WebGL，无外部依赖）。6 个纯 numpy 测试。
- 新增独立服务 `mapping-view`（`perception/deploy/service.yml`），并在
  `Dockerfile.jetson` 中安装 `mapping_web.py`。
- 为什么必须这样：Bumi 的 DDS 被 `dds-local.xml` 锁在回环，本地电脑的 rviz
  看不到机器人话题；画布又只能显示卡片自带的预览端口。
- `perception/docs/bumi-deploy.md` 重写为新手步骤：SSH 检查、rsync 代码、
  在 Bumi 上原生构建镜像（tmux）、更新编排镜像标签、单独启动彩色页、
  画布操作顺序、验证与回滚。
- 同步做了画布监控加固（`monitor-dashboard.js` 格式回退）和状态里的 `flat_floor`。
