# Bumi 部署与卡片测试（本次改动）

写给要在 Bumi 上验证这批改动的人。这两个平地开关在本仓库的部署配置里**已经打开**
（`planar_floor: true`、`flat_floor: true`），因为 Bumi 的测试场地是平地。
坡道、楼梯、多层场景必须改回 `false`。画布启动和监控不需要本地显示器。

## 1. 这批改动包含什么

| 改动 | 文件 | 默认 | 打开后做什么 |
|---|---|---|---|
| 步态门控 | `plugins/rgbd_gait_gate.py`、`plugins/rgbd_fusion.py` | 已启用（沿用原分支） | ESKF 落地冲击窗口、支撑段竖向零速更新 |
| 航向由腿式里程计决定 | `plugins/external_odometry_fusion.py` | 无 IMU 重力时等同原行为 | 有可信 IMU 姿态时，视觉只修正水平位置，不改航向 |
| 卡片内注入平面与重力 | `plugins/rgbd_external_input.py`、`plugins/rgbd_imu.py` | `rgbd_odometry.planar_floor: false` | 用相机 IMU 实测姿态给腿式里程计补 `motion_model: planar` 和 `vendor.body_gravity`，不需要改驱动；姿态优先用插值，没有后一帧时保持最近一次实测样本（≤100 ms），并按保持时长声明误差上限 |
| 重定位失败切换分段 | `plugins/pointcloud_slam_ros.py` | 始终启用 | 原生重定位连续失败 5 s 后结束本段、开新段，避免后续数据全丢 |
| 平地 3DoF | `plugins/pointcloud_slam_rtabmap.py` | `pointcloud_slam.flat_floor: false` | `Reg/Force3DoF=true`，z/俯仰/横滚固定为 0，防止上飘；**坡道楼梯不可用** |
| 彩色建图监控 | `sim/view_mapping.py`、`sim/mapping.rviz` | 外部工具 | 同时显示原始预览（灰）与真彩色建图 |

`config.yaml` 对应片段：

```yaml
  rgbd_odometry:
    enabled: true
    planar_floor: true       # 平地部署；坡道/楼梯/多层改为 false
  pointcloud_slam:
    enabled: true
    flat_floor: true         # 平地部署；坡道/楼梯/多层改为 false
```

## 2. 机器人上有什么，为什么这样部署

先理解三件事，后面的步骤才不会迷路：

1. **Bumi 上跑两个容器**：`embodied-perception`（里程计、建图等卡片逻辑）和画布服务
   `phanthy-motus-agent-core-1`。你在本地电脑上打开的就是画布网页。
2. **Bumi 的 ROS 通信被锁在本机回环**（`/opt/phanthy-motus/dds-local.xml`），所以
   **本地电脑不能用 rviz 直接连机器人的话题**。彩色建图必须做成“在机器人上运行、
   用浏览器打开”的网页，也就是本仓库的 `mapping-view` 服务。
3. 两个镜像里的代码都来自本仓库；改了 `perception/plugins` 或画布前端，就必须
   **重新构建对应镜像**。`config.yaml` 也是打进 perception 镜像的。

## 2A. 准备（在 Bumi 上做一次）

通过 SSH 登录 Bumi：

```bash
ssh <你的用户名>@<Bumi的IP>
```

确认环境（把结果记下来）：

```bash
lsb_release -a                 # 应显示 Ubuntu 22.04
docker --version               # 必须能运行
docker ps --format '{{.Names}}	{{.Image}}'
df -h ~                        # 至少留 20 GB
```

找到机器人现在用的编排文件：

```bash
grep -rn "image:" /opt/phanthy-motus/*.yml | head
```

记下 `embodied-perception` 和 agent-core 的镜像名和标签。

## 2B. 把代码放到 Bumi 上

本仓库的改动还没提交，所以用拷贝而不是 git pull。**在本地电脑**执行：

```bash
rsync -av --exclude .git --exclude 'perception/sim' \
  ~/work/phanthymotus/ <用户名>@<Bumi的IP>:~/phanthymotus-build/
```

没有 rsync 就用 tar：

```bash
tar czf - --exclude .git ~/work/phanthymotus | \
  ssh <用户名>@<Bumi的IP> 'mkdir -p ~/phanthymotus-build && tar xzf - -C ~/phanthymotus-build'
```

然后在 Bumi 上进入源码目录（`ls ~/phanthymotus-build` 确认层级）。

## 2C. 构建 perception 镜像（在 Bumi 上，用 tmux 防止断线）

```bash
cd ~/phanthymotus-build/phanthymotus      # 以上一步实际路径为准
tmux new -s build
./deploy/build_perception.sh --jp-version 6.1 --mirror tuna
```

- `--jp-version` 用机器人实际的 JetPack：6.1 或 5.11（不确定就先运行一次，
  脚本会报错提示）。
- 没有 `deploy/.env` 时脚本只在本地构建、不推送，这没问题。
- 构建结束会打印完整镜像名，例如
  `local/phanthy-motus/perception:release.261204.abcd123-jetson-jp6.1`，**记下来**。
- Jetson 上构建通常要几十分钟，期间不要关掉 SSH；用 `tmux` 后按 `Ctrl-b d` 可以退出，
  再 `tmux attach -t build` 回来看。
- 构建失败最常见原因：磁盘不足、镜像源连不上。按报错处理后重跑。

只有想同时更新画布网页时，才需要构建 agent-core：

```bash
./deploy/build_core.sh
```

（它会打印 agent-core 的镜像名。）

## 2D. 让机器人使用新镜像

编辑 `/opt/phanthy-motus` 里对应的编排文件，把 perception 的 `image:` 改成第 2C 步
打印的新名字；如果要更新画布，同样改 agent-core 的 `image:`。然后：

```bash
cd /opt/phanthy-motus
docker compose up -d perception agent-core     # 文件里的服务名以实际为准
```

如果编排文件是 `__IMAGE__` 模板（由你们的部署流程渲染），按你们平时的方式替换；
本质就是“把镜像标签换成新的”。

检查：

```bash
docker ps --format '{{.Names}}	{{.Image}}	{{.Status}}'
docker logs --tail 50 embodied-perception | grep -E "planar_floor|flat_floor"
```

## 2E. 启动彩色建图网页（不需要改编排）

用第 2C 步的镜像名，在 Bumi 上启动一个独立容器：

```bash
IMAGE=local/phanthy-motus/perception:release.261204.abcd123-jetson-jp6.1   # 换成你的
docker rm -f embodied-mapping-view 2>/dev/null || true
docker run -d --name embodied-mapping-view --restart unless-stopped \
  --runtime nvidia --network host --ipc host --pid host \
  -e ROS_DOMAIN_ID=42 -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
  -e FASTRTPS_DEFAULT_PROFILES_FILE=/opt/phanthy-motus/dds-local.xml \
  -v /opt/phanthy-motus/dds-local.xml:/opt/phanthy-motus/dds-local.xml:ro \
  $IMAGE python3 /work/tools/mapping_web.py --port 8099
```

检查：

```bash
docker logs --tail 20 embodied-mapping-view     # 应看到 mapping viewer on http://0.0.0.0:8099/
ss -ltn | grep 8099                              # 端口在监听
```

然后**在本地电脑的浏览器**打开：

```
http://<Bumi的IP>:8099
```

页面里：拖动旋转、滚轮缩放、双击复位。开图之前页面会显示“等待建图数据”，
开始建图后每 2 秒刷新一次彩色点云。

可选：如果已经在机器人上做了相机安装标定，把标定文件放到
`/opt/phanthy-motus/mount.json`，在启动命令里加 `--mount /opt/phanthy-motus/mount.json`。

## 3. 平地测试配置（本仓库已打开）

部署配置里两个开关已为 true：

```yaml
rgbd_odometry:  { enabled: true, planar_floor: true }
pointcloud_slam:{ enabled: true, flat_floor: true }
```

- `planar_floor`：卡片用相机 IMU 的姿态给腿式里程计补平面声明和重力。它是"地面是平的"这个假设，
  只在该区域为平地时开启；坡道、楼梯、多层必须关闭。
- `flat_floor`：建图只用 x/y/朝向，z 和俯仰横滚固定为 0。同样只用于平地。

## 4. 相机安装标定（可选，建议做）

录包标定（机器人静止站在平地上录 20 秒即可）：

```bash
# 在机器人或同一 ROS 域的另一台机器上录一段
ros2 bag record -o /tmp/stand /ubuntu/camera/depth /ubuntu/odometry_input/info \
    /ubuntu/state/imu /ubuntu/camera/rgbd/body_mount
# 用录包标定
python3 perception/sim/calibrate_mount.py --bag /tmp/stand --out ~/data/bumi/mount.json
```

输出里的 `corrected` 是相机到机身的旋转。部署到建图卡时，把它写进部署配置
（`pointcloud_slam.child_from_cloud`，静态外参，格式为 4×4）：

```yaml
pointcloud_slam:
  child_from_cloud: [[...], [...], [...], [0,0,0,1]]
```

注意：写入手动外参后，建图卡不再跟踪实时的 `body_mount` 变化，适合相机固定安装的机器人。
不写这一项时，地图会保留约 10° 的相机俯仰误差（地面轻微拱起），不影响功能验证。

## 5. 彩色建图：两层分别在哪里看

- **画布监控**：显示卡片自带的预览端口 `/pointcloud_slam/map`（不带颜色，按高度着色）
  和 `/pointcloud_slam/status`。这是画布能看到的内容。
- **彩色建图网页**：`http://<Bumi的IP>:8099`（第 2E 步启动）。显示真彩色点云、
  优化轨迹、回环/邻近链接的统计。

为什么不用本地 rviz：Bumi 的 DDS 只允许本机回环通信（`dds-local.xml`），
本地电脑连不上机器人的话题。网页方案把渲染放在机器人上，只把画面传给浏览器。

彩色页面的数据来源：建图卡每个地图节点的采集时间匹配录到的彩色/深度图，
按该节点**当前优化后的位姿**重建，所以回环校正后颜色会跟着几何一起修正。

页面参数（可选）：`--voxel 0.04` 点间距、`--max-points 250000` 点数上限、
`--max-range 6` 深度量程。真人多、地图大时可以把 `--max-points` 调低。

## 6. 画布（无显示器机器人）

画布在本地电脑上通过 agent-core 连机器人即可，不需要机器人接显示器：

- 项目启动会对每张已连接的卡片发 `start`；RGB-D 卡需要彩色、深度两路声明，
  建图卡需要 `state/odom` + `sensor/pointcloud2`（可选彩色图）。这些由 Core 自动收集。
- 建图是第二步动作：在 `pointcloud_slam` 卡片上选择 `start_mapping`、填地图名后执行。
- 画布切到「监控」模式，会按卡片输出端口生成面板：`/pointcloud_slam/map`（建图预览）
  和 `/pointcloud_slam/status`（状态，含 `connected_nodes`、`flat_floor`）。
- 本仓库对 `agent-core/web/js/monitor-dashboard.js` 做了一处加固：卡片声明的输出格式在话题
  出现前就生效，这样先开监控、后启动项目也能正确使用建图渲染器。

## 7. 上机器人验证清单

1. 启动 RGB-D 卡片（有相机 IMU 和腿式里程计），`info` 里应看到：
   - `mode.effective = eskf_depth`（不是 `visual`）；
   - `fusion.gait` 的 `impacts` 在机器人起步后开始增加，`zero_velocity_updates` 随支撑段增长；
   - `external_fusion` 里出现 `body_gravity_stamp_ns`（说明平面声明与重力被融合采纳）。
2. 启动建图卡，`/pointcloud_slam/status` 里 `integration = admitting`、`connected_nodes` 增长。
3. 若 VO 中途重启，日志出现 `native relocalization searching for 5 s` 后应自动开新分段，
   地图继续增长（保存后 `1.json` 里 `segments` 数量 > 1，`relation_to_previous` 为
   `unknown_separate_origin`）。
4. 平地测试时节点 z 应恒为 0（`flat_floor: true`）；关闭时观察 12 分钟高度漂移。
5. 彩色监控里同时看到灰色原始预览和真彩色层；地图边缘没有整块错位。
   - 画布（网页）只能显示卡片自带的预览端口，**看不到真彩色层**；两层同时在 rviz 监控里。
   - 验证重力注入是否生效：`rgbd_odometry` 的 `info` 里，`vendor.external_fusion.body_gravity_stamp_ns`
     应几乎每帧都有；没有它说明 `planar_floor` 没打开或相机 IMU 没起来。

## 8. 回滚

把两个开关改回 `false`（坡道/楼梯/多层必须这样）、删除 `child_from_cloud`，重新部署即可；
平地部署也可以只关闭其中一个。
分段切换逻辑无法从配置关闭，它只在原生重定位持续失败时触发，正常跟踪时不会介入。
