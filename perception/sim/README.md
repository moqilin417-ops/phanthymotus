# x86 原生 RTAB-Map 回放准备（Ubuntu 22.04 + Humble）

目标：在 x86 主机上跑**与 Jetson 镜像相同**的原生 `rgbd_odometry`，再用 Bumi 录包驱动 `rgbd_odometry` 卡片。

## 为什么不用 apt 的 `ros-humble-rtabmap-ros`

卡片依赖打过补丁的原生行为，比如 `motus_rotation_hint`、`odom_info_lite`、`Vis/CorFlowPyramidWithGuess`，还有
`share/` 下的 `motus_*_v1` 能力标记。apt 版没有这些补丁。这里的脚本按
`Dockerfile.jetson` 的固定 commit、补丁顺序和 CMake 选项编译。编译结果只装到 `$SIM_ROOT`（默认
`~/work/native_x86`），不写 `/opt` 和 `/usr`。

## 步骤

```bash
cd ~/work/phanthymotus
sudo bash perception/sim/00_system_fix.sh   # 一次性：修复被删的 OpenCV 4.5，并装依赖
bash perception/sim/01_fetch.sh             # 拉取固定源码，校验 sha256，可以断点续传
bash perception/sim/02_build.sh             # 先编 core，再编 ros（可以分开：core / ros）
bash perception/sim/03_verify.sh            # 每项检查输出 PASS/FAIL，必须全部通过
```

生成卡片启动参数。所有字段都从录包读取，不靠手填：

```bash
. perception/sim/env.sh
python3 perception/sim/make_start_args.py --bag ~/data/bumi/bag --out ~/data/bumi/bag.start.json
```

## 本机已知问题（2026-12-03 排查结果）

| 问题 | 后果 | 处理 |
|---|---|---|
| dpkg 显示 `libopencv*4.5d` 已安装，但 `.so` 和头文件已经从磁盘上删除 | `/opt/ros/humble/lib/libcv_bridge.so` 加载失败 | `00_system_fix.sh` 用 `--reinstall` 重装 |
| `/usr/local/lib/cmake/opencv4` 是 4.13 的残留配置，没有对应的库 | CMake 会先找到它 | `env.sh` 固定 `OpenCV_DIR` 指向系统 4.5 |
| `~/.bashrc` source 了 `~/下载/vision_opencv`（cv_bridge 链接的是已经删掉的 OpenCV 4.13），还有两个 Radar 工作区 | 运行时会加载错误的 cv_bridge | 所有脚本都只通过 `env.sh` 进入干净环境 |
| pip 装了 `opencv-python 4.8` 和 `opencv-python-headless 4.10` | Python 端的 `cv2` 和 C++ 端不是同一个版本 | 对卡片无影响（卡片 Python 侧只解码 JPEG），但不要把两者的 ABI 混用 |
| 没有 Docker | 不能直接复用镜像 | 直接在主机上编译；`Dockerfile.jetson` 是 aarch64 + L4T 专用 |

## 录包事实（已经从包里核实）

- 三个包的分片散落在 7 个分卷里。`~/data/bumi/<bag>/` 下用符号链接把它们合并起来，`ros2 bag info` 和 `play` 都能直接读。
- 彩色图：JPEG，640×480，约 20 Hz。深度图：`16UC1; compressedDepth zlib`，是裸 zlib 流，每单位 1 mm，
  `frame_id` 与彩色图相同（`ubuntu_rgb_optical`），已经和彩色图对齐。
- 内参来自 `/ubuntu/odometry_input/info`：fx 603.86、fy 603.58、cx 324.98、cy 250.25，D 全为 0。
- 图像 header 时间戳比录包接收时间早约 119 ms，所以是**采集时间**，不是发布时间。
- 录包里原生视觉输出只有约 3 Hz，比相机 20 Hz 低得多。本机复跑时要对比这个频率。
- `bag-main` 和 `bag-resumed` 每次重启都会换一个 `rgbd_<hex>` 视觉话题。

## 回放时的隔离

`env.sh` 设置了 `ROS_DOMAIN_ID=77` 和 `ROS_LOCALHOST_ONLY=1`，避免和机器人或其他 ROS 图串线。
Humble 的 `ros2 bag play` 不支持排除话题，所以用 `play_inputs.sh` 白名单只播放卡片输入。
录包里的原生输出（`/rgbd_*`、`/rgbd_odometry/*`、`/pointcloud_slam/*`）不会被重新发布，
也就不会和本机新跑出来的输出混在一起：

```bash
bash perception/sim/play_inputs.sh ~/data/bumi/bag --rate 0.5
```

## 跑卡片 + 可视化

为什么不用 `ros2 bag play`：卡片用主机当前时间判断帧有没有过期（超过 1 s 就算过期），录包里的时间戳是几小时前的，直接播放全部会被判过期。
`replay_now.py` 给所有采集时间戳统一加上同一个偏移，平移到"现在"，帧间、图像与 IMU 之间的相对时序完全保持不变。

一键运行（卡片 + 原生 RTAB-Map + rviz2，然后回放）：

```bash
bash perception/sim/live.sh ~/data/bumi/bag              # 实时速度
bash perception/sim/live.sh ~/data/bumi/bag --rate 0.5   # 半速
bash perception/sim/live.sh ~/data/bumi/bag-main --start 60 --duration 40
```

rviz2 里显示的内容（固定坐标系 `sim_odom`）：

| 图层 | 颜色 | 来源 |
|---|---|---|
| Card state/odom | 橙 | 卡片输出 `state/odom` |
| Native RTAB-Map visual | 蓝 | 原生子进程 `/<segment>/visual` |
| Card camera pose | 坐标轴 | 卡片当前位姿 |
| Color camera | 图像面板 | 回放的彩色图（每 3 帧显示 1 帧） |
| Native F2M local map | 大点，绿色表示当前帧匹配上 | 原生 `/<segment>/odom_local_map`，也就是 RTAB-Map 跟踪用的特征地图 |
| Dense map | 彩色小点 | 用卡片位姿把深度关键帧反投影后累积，体素 3 cm，量程 4 m |

稠密图不是 SLAM 地图：没有回环，只用来直观判断位姿，墙面出现重影就说明位姿在漂。
关键帧条件是位移超过 8 cm、转角超过 4°，或者距上一个关键帧超过 1 s。
可以用 `view_live.py --voxel/--max-range/--stride` 调整。

卡片每开一个新 segment，两条轨迹都会清空重画，因为新 segment 有新的原点。
关掉 rviz2 或按 Ctrl-C 后，结果写到 `~/data/bumi/<bag>.live.jsonl`，原生日志写到 `.estimator.log`。

也可以分开运行：`run_card.py`（卡片）、`view_live.py`（转换成 rviz 能显示的类型）、`rviz2 -d replay.rviz`、`replay_now.py`（回放）。

## 用录包建图

```bash
python3 perception/sim/map_bags.py --name bumi_all_leg \
    --bags ~/data/bumi/bag ~/data/bumi/bag-main ~/data/bumi/bag-resumed     # 默认接腿式里程计
python3 perception/sim/show_saved_map.py --list                            # 机器人存下的地图（1 2 3 3f）
python3 perception/sim/show_saved_map.py --map <名字或 0.db 路径> [--ply out.ply] &
rviz2 -d perception/sim/saved_map.rviz
```

`map_bags.py` 默认把腿式里程计作为第 4 路输入，和机器人的接法一样；`--no-leg` 可以关掉，但关掉后建图基本会失败，原因见 HANDOFF 第 10 节。

## 建图实时可视化

```bash
bash perception/sim/live_mapping.sh <地图名> [map_bags.py 参数]
```

点云按高度着色（蓝 → 红）。回环用红线、邻近链接用蓝线。一层地面如果被画成两层，颜色会直接分开。

## 机器人上的实时彩色建图

不依赖回放，直接在机器人（或同一 ROS 域的工作站）运行：

```bash
. perception/sim/env.sh
python3 perception/sim/view_mapping.py --mount ~/data/bumi/mount.json &
rviz2 -d perception/sim/mapping.rviz
```

- 相机内参从 `/ubuntu/odometry_input/info` 读取，深度比例从 `camera_meta` 读取（缺失按 1 mm），
  安装矩阵优先用 `--mount` 标定文件，其次 `/ubuntu/camera/rgbd/body_mount`。
- rviz 默认**同时显示两层**：灰色的是卡片原始预览（画布同款），真彩色是按节点位姿重建的着色地图。
- `--height-colour` 可以把原始预览改回按高度着色。
