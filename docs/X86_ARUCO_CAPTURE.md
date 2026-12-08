# x86 ArUco 数采工作台

独立入口：`python3 -m insight_capture.aruco_capture.app`。不启动原 Dashboard、SuperPoint/SuperGlue、建图器或夹爪 VIO。算法不要求 CUDA/GPU，4090 无需参与首版定位。

## 启动

在 Ubuntu x86 主机安装 Docker 和 Compose：
```bash
# 安装 Docker
curl -fsSL https://get.docker.com | sudo sh

# 设置 Docker 开机启动
sudo systemctl enable --now docker

# 当前用户加入 docker 组
sudo usermod -aG docker $USER

# 安装 Docker Compose v2
sudo apt update
sudo apt install -y docker-compose-v2

# 查看版本
docker --version
docker compose version
```

然后在本分支根目录执行：

```bash
# 首次构建
docker compose -f deploy/aruco/compose.yml build --build-arg PIP_INDEX_URL=https://mirrors.aliyun.com/pypi/simple/
docker compose -f deploy/aruco/compose.yml up -d

# 重新构建
docker compose -f deploy/aruco/compose.yml up --build -d
```

浏览器访问 `http://localhost:8770`；其他电脑访问部署主机的局域网地址、端口 `8770`。

```bash
docker compose -f deploy/aruco/compose.yml logs --tail=100
docker compose -f deploy/aruco/compose.yml down
```

没有 Compose/Buildx 插件时，也可直接运行：

```bash
DOCKER_BUILDKIT=0 docker build --network host -f deploy/aruco/Dockerfile -t insight-aruco-capture:local .
mkdir -p outputs/aruco-capture outputs/lerobot_datasets
docker run -d --name insight-aruco-capture --network host --init \
  --restart unless-stopped --stop-signal SIGINT \
  -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
  -e ARUCO_DEVICE_ROOT=/host-dev \
  --device-cgroup-rule='c 81:* rw' \
  --device-cgroup-rule='c 188:* rw' \
  --device-cgroup-rule='c 166:* rw' \
  -v /dev:/host-dev:ro \
  -v "$PWD/config/devices/x86-aruco/capture.json:/app/config/devices/x86-aruco/capture.json:ro" \
  -v "$PWD/outputs:/app/outputs" \
  insight-aruco-capture:local
```

下载较慢时可在构建命令中添加 `--build-arg PIP_INDEX_URL=https://mirrors.aliyun.com/pypi/simple/`，仅影响镜像构建，不修改主机全局 pip 配置。

停止用 `docker stop insight-aruco-capture`，再次启动用 `docker start insight-aruco-capture`，日志用 `docker logs --tail=100 insight-aruco-capture`。代码修改后重新构建镜像并重建容器，录制数据保留在宿主机目录；配置修改只需停录后重启容器。

这是独立服务和端口，不需要切换原 Dashboard 的 live profile。已有 Python/ROS 环境也可以直接运行：

```bash
source /opt/ros/humble/setup.bash
python3 -m insight_capture.aruco_capture.app --config config/devices/x86-aruco/capture.json
```

依赖见 `deploy/aruco/Dockerfile`。镜像使用 ROS Humble/Ubuntu 22.04 的多架构基础镜像，不包含 Jetson、TensorRT、模型权重或浏览器。相机发现使用 host 网络；设备须与主机网络互通，`ros_domain_id` 须与 Insight9 一致。

## 各采集流程与相机外参

| 流程 | 定位来源 | 原点及配置 | 运行位置 |
| --- | --- | --- | --- |
| X86 二维码／RGB 定位 | 头部 RGB 观察夹爪 ArUco 立方体，再接 TCP 偏移 | `capture.json` 的 `head`、`tcp`、标记几何；输出为首帧重力参考系或桌面码参考系 | `aruco_capture.app`，本机采集、定位、录制 |
| 分离式二维码采集 | RGB 或红外双目观察相同类型的标记 | `profiles/split.json` 叠加配置，话题前缀 `/c1`；标记尺寸、鱼眼设备、帧率和桌面码设置可与一体式不同 | RDK X5 原始录制，主机实时／离线定位；复用同一套外参逻辑 |
| 遥操作采集 | Marvin 实测关节角正运动学及夹爪反馈 | 原始指尖在机器人 W；按安装公式换算物理 IMU 位置 | `teleop.py`、`marvin.py`，与 ArUco 解算来源不同 |
| 主 Dashboard／建图采集 | 各 Insight 相机 VIO、稀疏建图／全局定位 | `config/devices/*/cameras.json` 的相机、双目中心及 `camera_center_to_tcp`；不是 X86 的首帧二维码参考系 | `insight_capture.runtime`，可运行于 Jetson／其他主机 |

**2026-12-08 外参约定修正**：`A_from_B` 表示把 B 中的点转换到 A。`head.imu_frame` 是历史配置名，表示配合 VIO 位姿使用的跟踪帧；X86 当前配置为 `camera_imu_optical`，在已读取的设备 TF 中与左目重合。新增 `head.physical_imu_frame` 明确安装公式所用的 IMU 帧 `camera_imu`，两者通过设备 TF 连接，不能当作同一个原点。保留现有 VIO 跟踪帧，不根据名称猜测或平移原始 VIO 数据。

新录制在 `session.json` 保存版本化的 `camera_frames`：`pose_frame`、`physical_imu_frame`、`rgb_frame`，以及 `pose_from_rgb`、`pose_from_imu`（平移单位 m）。同时保存方向明确的 `imu_to_rgb`：

```text
p_rgb = imu_to_rgb × p_physical_imu
imu_to_rgb = inverse(pose_from_rgb) × pose_from_imu
world_from_rgb = world_from_pose × pose_from_imu × inverse(imu_to_rgb)
```

旧字段 `imu_from_rgb` 保留用于兼容，其原义是 `pose_from_rgb`。实时定位保持这个方向；离线重算、回放、头部位姿导出、手部图像投影和旧参考系迁移由 `camera_frames.py` 统一解析，新格式中矩阵方向不一致会报错。相机原始标定文件的轴向可能与校正图像使用的 TF 不同，本程序使用匹配输入图像的设备 TF，不写入 holder/CAD 偏移或固定的 50 mm 外参。

导出 UMI 到机器人 W 时，设 G 是录制的重力参考系、I 是物理 IMU，且按 pan = 0 将 G 轴与 W 对齐：

```text
p_W_G = p_W_I（安装公式）− p_G_I（由录制参考系和 pose_from_imu 计算）
p_W_tip = p_G_tip + p_W_G
```

G 原点在左目／`imu_optical` 时，不能直接用安装公式的物理 IMU 位置平移全部指尖。旧录制仍按旧外参回放和重算；缺少跟踪原点到物理 IMU 的关系时，机器人 W 导出会报错，需补充对应设备的明确标定关系。W 导出版本标记也已更新，避免与使用旧原点算法的数据集混合累加。桌面参考系不适用此 W 假设。

一体式和分离式都要求配置的物理 IMU TF 就绪后才能开始新的 UMI 录制。分离式需用 `deploy/rdk_x5/deploy_edge.sh` 更新板端，脚本会一并部署共享的 `camera_frames.py`。本次代码验证包括非零旋转／平移、已读取的设备 TF 数值、板端与主机一致性、RGB 投影、W 原点补偿和旧数据读取；2026-12-08 设备未连通，现场 VIO 参考点与设备标定的核验仍需在连接后进行。

## 录制方式：分离式 / 一体式

- **分离式**：Insight9、鱼眼和编码器接在 RDK X5 板子上，板子把数据录到它的 TF 卡上（见下一节）；这台电脑负责检测、解算和可视化，停止录制后录制自动拷过来。
- **一体式**：设备直接接这台电脑（或一块板子），检测、解算和录制都在这里。

实时页上方「录制方式」按钮一键切换。录制、导出、离线重算、静止检测 / 预标注、从板子拷贝录制都不在进行时才能切。切换会重启工作台：同一个进程原地重启，Docker 容器不用动，约几秒到十几秒，页面等它起来后自动刷新。选择存在 `outputs/aruco-capture/_record_mode.json`，优先于 capture.json：capture.json 有 `edge` 时默认分离式，板子地址也取自这里，没有就用 `192.168.127.10:8765`。

两种方式的设备接在不同的机器上，设备绑定（`rgb`、`serial`，含每路相机的曝光）各存一份：切换时当前方式的存进 `_record_mode.json`，切回来时恢复。第一次切到某种方式时沿用当前的绑定，在「设备连接与端口」里扫描、重新绑定一次即可；采样率、VIO、定位方式和桌面坐标系两种方式共用。新的方式起不来时（比如一体式下 ROS 初始化失败）自动改回原来的方式，页面上说明原因。

两种方式的设备不一定是同一套：229 本机接的 Insight9 发 `/base_insight9` 的话题，RDK 板子上的 Insight9 发 `/c1` 的，帧率、鱼眼相机也不同。所以 `capture.json` 只描述这台电脑自己的设备（一体式），分离式另有 `config/devices/x86-aruco/profiles/split.json`：只写和一体式不同的键（`edge` 板子地址、`/c1` 的 Insight9 话题、帧率、鱼眼相机与曝光、`table_marker`、`dds_interfaces` 等），分离式启动时叠加在 `capture.json` 上（`profiles.py`：对象逐键合并，其余整体替换；cube 几何等共用）。没有这个文件时分离式直接用 `capture.json`。遥操作采集只在一体式下可用（机械臂接在这台电脑边上），分离式下不显示「遥操作」按钮。

## RDK X5 采集板模式（edge）

Insight9、4 路鱼眼和 2 个编码器都接在 RDK X5 上。**板子负责采集和录制**（存在板子的 TF 卡上，有没有笔记本都能录）；**笔记本负责检测、解算和可视化**：实时画面与轨迹、开始/停止录制、把录好的数据拷过来做离线解算、回放、标注和导出。

- 板子：`edge_agent.py`（systemd 服务 `insight-edge`）订阅 Insight9 的 ROS2 话题，用 `v4l2_reader.py` 读鱼眼（相机原始 JPEG 直通，带内核采集时间戳），读编码器串口。录制存到板子的 `~/aruco-capture/<名称>_<时间>/`，格式和工作台本机录制相同（`capture.sqlite3` + `session.json` + `segments.json`）：头部图像在板子上转成 JPEG（顺时针转 90°，同本机录制），鱼眼存相机原始 JPEG，VIO 和编码器开合度存 JSON；**不存位姿**，位姿在笔记本上离线解算。页面「定位」选「红外双目」时，板子还录 Insight9 的两路红外图（灰度 JPEG，质量 90，不旋转；`kind` 是 `infrared`、`name` 是 `left` / `right`，回放和导出不把它们当相机画面）和两路红外 CameraInfo、IMU→左红外外参（`session.json` 的 `stereo_infos`、`imu_from_left`，`tracking` 为 `stereo`），离线重算就在这对红外图上解算，和实时画面一样；选「RGB 彩色」时只录头部 RGB，离线重算只能在 RGB 上解算。双目离线重算和 RGB 一样用整幅 AprilTag 检测（实测 544×640 红外图里 cube 标记约 30 px，一条 19 秒的录制两只手 385/385 对都解出来；实时画面的 contour 检测也全部解出，但双目重投影误差大一些，0.28–0.42 px 对 0.16–0.24 px）。解出的位姿再挪到头部 RGB 画面帧上写（红外和彩色是 Insight9 各自的曝光，同一个时钟）：每个头部帧取前后两对红外，两边都有效就按时间插值（位置线性、姿态 slerp），否则取 10 ms 内的有效一对，否则记无效；结果和 RGB 重算一样一个头部帧一行。按红外帧写的旧结果回放里一帧也对不上，整条显示无效。板子上更早的录制只录了 RGB，离线只能在 RGB 上算，要选「红外双目」重新录。查一条双目录制的离线结果为什么不好：`docker compose -f deploy/aruco/compose.yml exec -T aruco-capture python3 - [录制名] < deploy/rdk_x5/stereo_diag.py`（标定、左右配对、VIO、两种检测各自的检出率、标记像素大小、整条链路的有效率和原因，示例图存到 `outputs/stereo_diag/`；不改动录制）。板子记住的是最后一次连接时笔记本的「定位」选择，学生单独录制也按它录。`t` 是板子单调时钟（录制开始为 0，鱼眼为内核采集时刻，其余为板子收到的时刻），Insight9 的源时间戳原样保留。
- 板子上的进程：`edge_agent.py` 是一个 Python 进程，所有线程共用一把 GIL，而板子是 Cortex-A55，单核慢。一次实测（录制时）GIL 被占着 89% 的时间，ROS 线程把 VIO 推迟约 0.5 秒、丢了三分之一，笔记本的双目定位等不到 VIO，框全部变橙色（`no VIO pose`）。所以能单独成进程的都单独跑：每路鱼眼一个 `v4l2_reader.py` 进程；Insight9 的 IMU（400 Hz）和三路 CameraInfo（各 20 Hz）由 `ros_side.py` 读，每 0.1 秒把 IMU 的平均值、内参变化（否则每秒一次）交给 `edge_agent.py`，这两类话题原来每秒约 460 次回调，每次约 1 ms。`edge_agent.py` 自己只订阅图像和 VIO；编码器串口直接用 `os.read` 读，不走 pyserial 的 `read()`。
- 板子保存最后连接的笔记本下发的配置（`~/insight_edge/board.json`：话题、cube 几何、采样率等，以及这块板子自己的设备绑定），重启后不接笔记本也能录。设备绑定以板子为准：笔记本连上时改用板子上保存的绑定；在页面里重新扫描、应用后存回板子。
- 板子上直接控制录制（不需要笔记本）：`python3 ~/insight_edge/edge_ctl.py status | start [名称] | stop | list | prune`。`status` 显示能否开始录制（等哪路数据）、剩余空间和还能录多久。
- 笔记本：`capture.json` 有 `"edge": {"host": "192.168.127.10", "port": 8765, "sync_port": 8766}` 时，`app.py` 不启动 ROS，由 `edge.py` 连接板子：实时数据按 `sources.py` 原来的逻辑交给 `Capture` 做检测和显示（笔记本自己不再录制）；页面上的开始/停止录制、设备扫描和夹爪标定命令都转给板子。去掉 `edge` 即回到设备直连本机、本机录制的模式。
- 拷贝：每次停止录制后、板子接上笔记本时，以及连接期间每 30 秒，笔记本把板子上还没拷过的录制拷到 `outputs/aruco-capture/`（逐个文件 SHA-256 校验，整条拷完才出现在列表里），在板子上标记“已同步”（其他笔记本不会再拷），随后自动离线重算（板子录制没有实时位姿；参考系在第一次离线重算时按板子记下的重力方向建立并写入 `session.json`）和静止检测草稿。录制列表里这一条依次显示「重算中」「已重算」「有草稿」，不用手动刷新；正打开着这条录制时，重算完自动换成离线轨迹并载入草稿（有未保存的修改时只提示，不覆盖）。不同板子的录制重名时，拷来的加 `_<板子 id>` 后缀。板子上的原件保留，清理用 `edge_ctl.py prune`（只删已同步的）。板子停止录制时，先把内存缓冲里的数据全部写到卡上、关好数据库，才把这条标成已停止（`session.json` 的 `stop_flush` 记着停止时缓冲了多少 MB、写完用了几秒），这之前列表里是 `stopping`，不会被拷走；拷贝时文件被改动就拒绝、稍后重拷，没写完的事务（`-journal`）先回滚。以前缓冲 120 秒没写完也照样标成已停止，拷走的是写了一半的文件，笔记本上就报 database disk image is malformed。板子上的原件是好的、只是笔记本上那份坏了时，删掉笔记本上那份，再删板子上这条的 `.synced`（`ssh sunrise@192.168.127.10 rm ~/aruco-capture/<名称>/.synced`），30 秒内会重新拷。拷之前检查笔记本 `outputs/aruco-capture/` 所在的盘：剩余空间要大于这条录制的大小再加 1 GB，不够就在页面上提示并每 30 秒重试；板子断开期间不重试，这条提示也随之清掉，板子连上后立刻再拷。
- 板子存储：剩余不足 2 GB 不能开始录制，录制中不足 0.5 GB 自动停止。4 路鱼眼（30 fps）加头部约 15 MB/s，每小时约 55 GB；定位选红外双目时再加两路红外，约 2–4 MB/s（视画面内容）。一张实测的 TF 卡：顺序写 33 MB/s，按录制的方式写 SQLite 约 25 MB/s，单次提交最长卡了 4.2 秒。所以要写的行先放在内存里（最多 256 MB，15 MB/s 时约 17 秒），写入线程一条 SQL 插入最多 64 行（一批只让出一次 GIL）。缓冲满了才丢，丢了多少记在 `session.json` 的 `queue_drops`；录制中「RDK 板子」一项会显示「录制丢了 N 条」并变黄，缓冲超过 64 MB 时显示「录制缓冲 … MB」。断电或程序退出时正在录的那条，在下次启动时自动结束（保留到最后一秒提交的数据，`session.json` 的 `error` 里有说明）。
- 页面：就绪面板多一项「RDK 板子」（链路延迟、板子收到和发出的 MB/s、板子 CPU 和温度、剩余空间和可录分钟数、拷贝进度；板子网口不到千兆全双工时显示「网口只有 … Mb/s」，正在丢帧时显示「正在丢帧 N 帧/秒」；延迟超过 1 秒、网口不足或正在丢帧时这一项变黄）；断线和拷贝失败的原因在告警行。板子正在录制时（无论谁开始的）页面显示录制中，可在页面上停止。
- 板子怎么把数据发给笔记本：状态、心跳和请求的回复（扫描设备、开始/停止录制等）总是先于样本发出；排队的消息成批发出，一批（最多 256 KB）一次写入。`edge_agent.py` 是多线程 Python，每次读写网口、管道、串口都要让出 GIL，而 ROS 回调线程忙的时候，抢回 GIL 要等上一个切换间隔（Python 默认 5 ms）。以前每条消息写一次，板子每秒只能发约 200 条，而它每秒要发 400 多条（约 220 帧图像、VIO 100 条、两个编码器）：样本越积越多，图像全部超时丢掉，千兆网线上页面也一帧画面都没有。现在一次写入带走上次之后攒下的全部消息，切换间隔也设成 1 ms（相机管道、串口的读取等得也少）；笔记本那边用 4 MB 缓冲读，一次读进很多条消息。图像排队超过 0.5 秒、其他样本超过 5 秒就丢掉不发（板子上照样每帧都录），所以链路跟不上时页面只是帧率变低，不会越积越延迟。录制拷贝也走这根线：笔记本和板子之间要千兆全双工，USB 转网口要插在 USB3 口上。查网线：`bash deploy/rdk_x5/link_check.sh`（网口速率/双工、错误计数、实测带宽）；查各路数据：`bash deploy/rdk_x5/edge_check.sh`（每路在板子上收到、发出和页面收到的帧率，以及在板子上录 10 秒测试、检查每路有没有丢帧）。丢帧按源时间戳的间隔算：间隔达到典型间隔 1.75 倍才算丢（66.7 ms 算丢 1 帧，100 ms 算 2 帧）；鱼眼 60→30 fps 隔帧取时偶尔隔两帧（约 50 ms），不算丢。
- 板子同一时间只服务一台电脑，工作台连着时其他连接会被拒绝。
- Insight9 不出话题时板子自己处理（`edge_agent.py` 的 `InsightGuard`）：Insight9 的 USB 网络和自带网页（`http://169.254.10.1/`）可能一直在、能 ping 通，相机程序却停了（它网页上的「Device Sleep」就是这个状态），这时任何 ROS_DOMAIN_ID 上都没有它的话题。板子要的 Insight9 数据断了 15 秒，就用它网页的那套接口去问：域号和板子不同就改用它的；在休眠就唤醒（`POST /api/insight-start`）；醒着却 60 秒都看不到它的话题，先重启它的相机程序（`insight-stop` + `insight-start`），再不行让它整机重启（`POST /api/reboot`，每 15 分钟最多一次），还不行就提示把 Insight9 的 USB 线和外接电源都拔掉重插。每一步都显示在页面头部相机的提示（`板子：…`）、`edge_ctl.py status` 和板子日志里。页面上的「Insight9 头部相机」面板显示它自己报告的状态（相机程序开/关、ROS 域号、话题前缀、版本、温度、运行时长）、板子每秒收到多少头部画面（和页面收到的对比）以及板子做过的处理，可以唤醒、休眠、重启相机程序、整机重启（录制中只能唤醒）；在页面上让它休眠后，板子不会自动唤醒它，要在面板上点「唤醒」。只唤醒、不让它重启：`insight-edge` 服务的启动命令加 `--insight-guard wake`；完全不管：`--insight-guard off`。Insight9 的网段由它网卡 MAC 的倒数第二个字节决定（`02:00:00:00:0a:01` → `169.254.10.x`），和板子网卡不在同一网段时也会在提示里说明。

部署：

1. 网线直连，工作台主机配固定 IP（板子是 `192.168.127.10`）：`bash deploy/rdk_x5/setup_rdk_link.sh`，确认链路是 1000 Mb/s。刷系统：TF 卡插读卡器接 Ubuntu 电脑，`sudo python3 deploy/rdk_x5/flash_tf_card.py <镜像.img.xz>`（不用解压；先校验镜像，写完把整张卡读回来逐字节比对，出错时打印出错的位置和内核日志，分得清是镜像、卡还是读卡器的问题）。板子刚刷完系统时：先 `ssh-keygen -R 192.168.127.10` 删掉旧系统的 SSH 指纹，再 `scp deploy/rdk_x5/after_flash.sh sunrise@192.168.127.10:/tmp/ && ssh -t sunrise@192.168.127.10 bash /tmp/after_flash.sh`：检查系统版本、ROS 2（tros）和 OpenCV，Insight9 的 USB 网卡没有地址时按它的 MAC 配上（`ego-insight-usb` 连接，板子用 169.254.10.2）。
2. 部署板子采集端：`bash deploy/rdk_x5/deploy_edge.sh`。它把 `edge_agent.py`、`v4l2_reader.py`、`devices.py`、`encoder_line.py`、`edge_ctl.py` 拷到板子的 `~/insight_edge/`，装成开机自启的 `insight-edge` 服务，检查 OpenCV（头部图像编码要用），设置 uvcvideo `limitsize=3`（4 路鱼眼共用一个 USB2.0 口），并关掉会探测编码器串口的 ModemManager 和不用的 EgoHalo。这些文件改动后重新执行；板子上的录制不受影响。
3. 工作台照常启动（见上一节）。新板子第一次接上时会拿到工作台的配置；在「设备连接与端口」里点「扫描设备」，为 4 路鱼眼和 2 个编码器选板子上的端口并应用，绑定存到板子上。

板子上的鱼眼按 720p MJPEG 60 fps 采集（`profiles/split.json`，DECXIN 鱼眼在 1280×720 MJPEG 下只有 60 fps 一档），录制时和一体式一样只写离每个头部帧最近的那一帧（`rgb_record` `"head"`，见下面「腕部相机落盘」）：板子上 Insight9 是 20 fps，所以每路鱼眼实际写 20 fps，比以前隔帧取的 30 fps 还少三分之一。发给笔记本实时画面的仍按约 30 fps（`UvcWorker.LINK_FPS`，按时间戳隔帧取），链路负载不变。以前（2026-12-08 前）是让 `v4l2_reader.py` 按内核时间戳均匀地隔一帧丢一帧，交出来 30 fps（间隔 33.3 ms）：留下奇数帧还是偶数帧取决于相机相位，和头部帧无关，用 229 上 77 条录制的真实时间戳回放，腕部帧和头部帧平均差 8.0 ms、最多 24 ms，10 ms 容差下只能配上 60%，25 ms 也只有 95%（偶尔连跳两帧）；按头部帧挑最多差 8.3 ms。`rgb_record` 设成 `"all"` 时 60 fps 每帧都写，约 28 MB/s，超过上面那张卡 25 MB/s 的写入能力；这时要把鱼眼帧率改回 30。注意：板子上每秒要经手的鱼眼帧多了一倍（4×60），部署后先用 `bash deploy/rdk_x5/edge_check.sh` 和 `board_diag.sh` 看各路帧率和 GIL 占用。排查：板子 ping 不通（比如换了板子）时在笔记本上 `sudo python3 deploy/rdk_x5/find_board.py`，开始后给板子断电再上电，它列出网口链路、笔记本这头的地址和到板子的路由，以及板子开机时发出来的包（用的哪个 IP、是不是在要 DHCP，还是一个包都没有）；一个包都没有、板子上平时会闪的那盏灯也不闪，就是系统没从 TF 卡起来：板子断电、TF 卡插读卡器接笔记本，`sudo python3 deploy/rdk_x5/check_tf_card.py` 检查文件系统、看卡里的系统版本和还没拷到笔记本的录制，加 `--copy-to outputs/aruco-capture` 把它们拷出来（拷来的录制没有离线位姿，要在页面上离线重算）；看板子开机卡在哪：板子的调试串口接到笔记本，`sudo python3 deploy/rdk_x5/serial_log.py` 抓开机日志；录制拷到笔记本后报数据库损坏：`scp deploy/rdk_x5/check_board_card.py sunrise@192.168.127.10:/tmp/ && ssh -t sunrise@192.168.127.10 sudo python3 /tmp/check_board_card.py`，查 TF 卡（型号、内核和文件系统报过的读写错误、写入 / 读回测试的速度和数据是否一致）、板子上每条录制自己的数据库是否完好、停止录制和写入出错的日志，加 `--fill` 把剩余空间写满再读回（查扩容卡）；板子日志 `ssh -t sunrise@192.168.127.10 sudo journalctl -u insight-edge -f`；工作台开着时 `bash deploy/rdk_x5/edge_check.sh`（各路帧率、10 秒测试录制）和 `bash deploy/rdk_x5/board_diag.sh`（鱼眼帧率、Insight9 实际频率、TF 卡速度、录制时谁占着 GIL、双目找 VIO 的结果）；不开工作台时，`python3 deploy/rdk_x5/edge_probe.py` 单独检查链路（各路帧率、带宽、延迟、板子负载、ROS 话题和 TF）。看 Insight9 自己的管理页面（相机程序开关、ROS 域号、话题前缀、网段）：笔记本上 `ssh -N -L 8080:169.254.10.1:80 sunrise@192.168.127.10`，浏览器打开 `http://localhost:8080`。

## 配置输入

唯一入口为 `config/devices/x86-aruco/capture.json`：

- `edge`：设备接在 RDK X5 上、由板子录制时板子的地址和端口，见 [RDK X5 采集板模式](#rdk-x5-采集板模式edge)；没有这一项时设备直连本机、本机录制。
- `ros_domain_id`：须与 Insight9 实际广播使用的 ROS domain 一致，不能照抄模板默认值——不同设备/网络需要用 `ros2 topic list`（配合 `ROS_DOMAIN_ID=<N>` 逐个试）实测确认。
- `head`：Insight9 已校正 RGB、CameraInfo、原始 VIO 话题（`image_topic`/`info_topic`/`vio_topic`），以及 IMU/RGB TF frame。三个话题各自独立订阅——只有确认对应话题真的存在发布者时才会绑定，不会对着空话题空等；没有内参、外参或新鲜 VIO 时不能起录。头部相机物理安装方向是横的，`capture.py` 会把每一帧顺时针旋转 90° 后再写入实时预览、录制的 `capture.sqlite3` 和最终导出的视频；这个旋转不是配置项，只影响人眼看到/导出的画面字节，ArUco 位姿检测继续用旋转前的原始帧和未变的相机内参，互不影响。
- `arms`、`tcp`、`cube_marker_relative_localization.targets`：左右手标记编号、几何及既有硬件外参，`camera` 字段用 `gripper_left`/`gripper_right` 命名（对应主 Dashboard 里的 `insight3_b`/`insight3_a`）。沿用当前硬件，无须夹爪相机上报 VIO；cube 标记具体布局和坐标系见 [Cube Marker 布局](#cube-marker-布局)。
- `rgb`：附加相机列表，当前实际部署为 4 路 UVC（左右手各上/下两路），**每次更换主机都需要使用 `ls -l /dev/v4l/by-path` 命令确认相机输出的路径**。除 `name`/`device`/`width`/`height`/`fps` 外，还支持：
  - `auto_exposure: false`：关闭自动曝光；`true`：明确切回相机自动曝光（UVC 相机会记住上次设的模式，所以要明确设回去）；不写这个字段则不动相机当前的设置
  - `exposure_time_absolute`：配合 `auto_exposure: false` 固定曝光时间，单位 0.1 ms（156 = 15.6 ms，30 fps 时最长约 333），数值越小画面越暗；取值范围因相机而异，用 `v4l2-ctl -d <device> --list-ctrls-menus` 查具体相机支持的区间；不填则冻结在切换到手动模式那一刻的自动曝光值上，不会再变
  - 这两项在页面「设备连接与端口」里每路相机都能改，上面还有一行「RGB 相机曝光（一起设）」，填好点「填到 N 路相机」再「应用设备选择」：只重开设置变了的相机，接板子时由板子重开。换场地、灯光变了画面发白（过曝）就把数值调小，发暗就调大。在 50 Hz 交流电的灯下画面若出现横纹或一闪一闪，把曝光设成 100（10 ms）的整数倍。选「自动」要板子上的 `v4l2_reader.py` 是新的（重新执行一次 `bash deploy/rdk_x5/deploy_edge.sh`）；只改手动曝光值不用重新部署板子。相机刚上电时，有的 UVC 相机开始出图后会把曝光改回自己的默认值，打开相机时设的就丢了：`v4l2_reader.py` 在出图后第 1、30、90 帧把相机实际的曝光读回来，不对就再设一次。查相机此刻实际的曝光和配置是否一致：`ssh sunrise@192.168.127.10 python3 - < deploy/rdk_x5/check_exposure.py`
  无对应设备时显示缺失并降低有效率。
- `serial`：编码器输入列表，`hands` 字段取 `"left"`/`"right"`（一个串口只对应一只手的单通道编码器）或 `"both"`（同一个串口输出双手数据）。
- `fps`：导出与 QC 的统一采样率，同时也是实时页视频预览与状态轮询的节奏（页面右上角可直接改，改完立即生效；仅影响下次开始录制起的导出网格，不影响已录数据）。原始输入按实际收到的数据保存。
- `fps` 和 `sync_tolerance_ms` 要和最慢的必需数据源相配。对齐时每个源样本最多对上一个网格帧，且只取离网格时刻不超过容差的样本。Insight9 的彩色和红外（也就是 cube 位姿）现在是 20 fps：在 30 Hz 网格上它们最多占 2/3 的帧，而且相邻两帧不可能都有，回放的红绿条就整条红、3D 轨迹一段也画不出来（按实测帧率模拟：30 Hz、10 ms 时全部有效 1.4%）。容差小于半个网格间隔时，各自运行的相机能不能对上网格取决于相位，也会成段缺失。所以接 RDK 板子时用 `fps` 20、`sync_tolerance_ms` 25（同一模拟 98–99%）。板子开始录制时自己再核一遍（`edge_agent.py` 的 `fit_grid`）：页面「采样」高于最慢的必需数据源（按 Insight9 时间戳实测的帧率、各路鱼眼配置的帧率）时降到它，容差不小于它帧间隔的一半，结果写进这条录制 `session.json` 的 `config` 和 `grid`（配置值、Insight9 实测帧率、实际用的值），板子日志里有一行「录制网格按 Insight9 实际 … fps 定为 … Hz、容差 … ms」；所以页面上「采样」忘了改，录出来也对得上。更早录的录制保留录制时的网格，改它用 `deploy/rdk_x5/set_grid.py`（在容器里运行：`docker compose -f deploy/aruco/compose.yml exec -T aruco-capture python3 -u - < deploy/rdk_x5/set_grid.py`；只改 `session.json` 里这两项，原文件留作 `session.json.grid-backup`，`--undo` 恢复；双目录制的离线结果若还是按红外帧写的旧格式，先就地重算；打印改前改后的有效率和 Insight9 帧到板子的额外延迟，延迟的 p90 超过 10 ms 左右就会丢网格帧）。
- 腕部相机落盘（`capture.json` 的 `rgb_record`，默认 `"head"`）：一体式和分离式（板子录制，`edge_agent.py` 的 `Recorder.add_camera`，同一个 `rgb_pick.py`）都是：DECXIN 鱼眼 1280×720 MJPEG 只有 60 fps 一档，相机照样跑 60 fps，但每路只写入离每个头部帧最近的那一帧（`rgb_pick.py` 的 `NearestToHead`），约一半，导出取的正是这些帧。不直接让相机出 30 fps，是因为鱼眼和 Insight9 没有硬件同步：60 fps 时最近的一帧最多差 8.3 ms，在 10 ms 容差内；30 fps 时最多差 16.7 ms，约 40% 的头部帧会配不上。腕部帧按 V4L2 采集时间、头部帧按到达时间比较（同一个 monotonic 时钟）；某路有了不早于头部帧的帧，就在它和前一帧里取近的，离头部帧超过 0.1 s（这路相机断了）不写，停止录制时补齐最后几帧。用 229 上 78 条旧录制按原写入顺序回放：保留 50.1% 的腕部帧，各路导出的对齐率与保留全部帧时完全相同。每小时录制约从 80 GB 降到 55 GB。`"all"` 恢复每帧都写。`session.json` 记录这条录制用的方式（没有这一项的旧录制是每帧都写），数据管理页详情显示为「腕部相机落盘」。

USB RGB 示例，替换 `rgb` 中对应项：

```json
{"name":"rgb_left_up","device":"/dev/v4l/by-path/pci-0000:00:14.0-usb-0:4:1.0-video-index0",
 "width":1280,"height":720,"fps":30,"auto_exposure":false,"exposure_time_absolute":156}
```

原始 ROS Image 示例：

```json
{"name":"rgb_left","topic":"/rgb_left/image_raw","compressed":false}
```

编码器实际使用的是 MT6701 磁编码器固件的单通道协议，每行 JSON：

```json
{"raw":1234,"angle_degree":12.34,"opening_mm":56.78}
```

固件还会输出 `{"info":"..."}`/`{"error":"..."}` 状态行（工作台会解析并显示，不当作开合度数据）。对应配置：

```json
{"device":"/dev/serial/by-id/usb-Espressif_USB_JTAG_serial_debug_unit_XXXX-if00",
 "baudrate":115200,"hands":"left",
 "left":{"scale_m":1,"offset_m":0,"max_width_m":0.10}}
```

`scale_m`/`offset_m` 是在固件已经算出的 `opening_mm`（毫米）基础上再做一次线性修正，默认 `scale_m:1,offset_m:0` 即直接信任固件读数（只做 mm→m 单位换算）。旧的"一行 JSON 同时输出双手"协议（`{"left":1234,"right":5678}`）仍兼容，`hands` 设为 `"both"` 即可。Compose 已挂载动态设备目录并允许 V4L2、USB 串口和 ACM 串口节点；无需事先写死设备编号。硬件协议如有变化只修改 `sources.py` 的 `serial_worker` 读取函数。

## 热插拔与扫描端口

实时采集页展开“设备连接与端口”，点击“扫描设备”，为各路 RGB 选择 USB 视频端口，或保留原 ROS 话题；编码器可选一个双手串口，或两个分别对应左右手的串口，并填写波特率。点击“应用设备选择”后立即重连，无需重启服务。录制期间允许扫描，停止录制后才能换绑。

- USB 相机和串口在启动时可以缺席；断线、读取失败或持续 4 秒无数据后关闭旧连接，每秒重试一次。USB 读取在可终止的子进程 `v4l2_reader.py` 里进行（相机原始 JPEG 直通，带 V4L2 内核采集时间戳），避免驱动阻塞拖住工作台。
- 成功收到图像或有效编码器数据后，自动清除对应设备的故障；其他设备故障和 VIO 重置等录制错误保留。原始采集缺失时间仍进入 QC，重连不会补造数据。
- 扫描只枚举视频采集节点，过滤元数据节点。优先绑定 `/dev/v4l/by-id/`、`/dev/serial/by-id/` 的设备标识；没有设备标识时使用 `by-path` 的 USB 插口标识。编号改变后会重新解析链接；既没有稳定标识又更换了编号时，请重新扫描选择，不能自动猜测左右设备。
  - **已知坑**：同型号 UVC 相机（本机用的 DECXIN）经常上报**完全相同**的 `by-id` 厂商字符串，多台同型号相机接上后 `/dev/v4l/by-id/` 只解析得出一组符号链接，没法用它区分具体是哪一台——这种情况必须改用 `by-path`（USB 物理插口）绑定，重插到别的口才需要重新扫描，不能指望 by-id 兜底。
- 页面选择保存到 `outputs/aruco-capture/_devices.json`，下次启动自动加载，仅覆盖 RGB/串口输入，不修改 Git 中的配置模板。要调整串口数值到米的标定，可修改该文件对应 `left`/`right` 标定字段后重启，或清除覆盖文件后使用模板配置。
- UVC 采集固定请求 MJPEG（`v4l2_reader.py`，相机不支持时报错），不会协商到相机的 YUYV 模式——同分辨率下 YUYV 常明显慢于 MJPG（比如 720p 下 YUYV 只有 10fps，MJPG 能到 60fps）。某路 RGB 实测帧率明显低于配置的 `fps` 时，先用 `v4l2-ctl -d <device> --list-formats-ext` 确认该分辨率下两种格式各自的帧率上限，不要只怀疑软件层。
- Insight9 图像、CameraInfo、TF 和 VIO 继续使用原 ROS 配置；扫描 USB 相机不会替代 Insight9 的 ROS/VIO 驱动。VIO 接收中断超过 2 秒后恢复，会更换轨迹参考系代次；正在录制的后续位姿无效，需要停止后新建录制，避免拼接未知坐标系。
- **Insight9 掉线自动重连**：ROS2 的中间件（`rmw_fastrtps_cpp`/`rmw_cyclonedds_cpp`，从 ROS2 Foxy 起）是"一个进程一个 DDS Participant"，不是"一个 Node 一个 Participant"——网络接口扫描只在进程启动那一刻做一次。如果 Insight9 的 USB 网卡（ROS Native 模式下表现为一张 `169.254.x.x` link-local 接口）是在容器**启动之后**才插上的，光等待或重新订阅是发现不了的，必须重建整个 rclpy 参与者才能重新扫描接口。工作台内置了一个后台看门狗（`sources.py` 的 `watch_head_interface`，每 1 秒检查一次）：一旦发现"Insight9 图像/VIO 数据不新鲜 且 出现了之前没见过的网络接口"，就自动重建一次 ROS 层——**只重建订阅 Insight9 的那部分**，UVC 相机和串口线程全程不受影响，不会跟着一起断线重连。日常仍建议先插好 Insight9 再启动容器；顺序反了也不需要手动重启，等 1-2 秒看门狗会自己处理。

Docker 使用 `/dev:/host-dev:ro` 和设备 cgroup 规则允许视频（81）、USB 串口（188）、ACM 串口（166）访问，以支持启动后新增设备；不需要静态 `--device` 节点。参见 [Docker 动态设备说明](https://docs.docker.com/engine/containers/run/#using-dynamically-created-devices)。

## 夹爪开合度标定

编码器固件（MT6701 磁编码器 + ESP32）自己维护一张"角度→开合度(mm)"的分段线性表，开机从 flash 加载，没有存过标定则用出厂默认值；实际开合度换算（`angleToOpening`）在固件里完成，工作台只是转发固件已经算好的 `opening_mm`。

**标定命令协议**（`sources.py` 的 `send_serial`，通过串口下行）：
- `start_cal`：进入标定模式，固件端标定点计数清零；进入后固件的遥测行会变成只有 `{"raw":...,"angle_degree":...}`（不含 `opening_mm`），工作台据此判断"当前处于标定模式"
- `{"opening_mm": <数值>}`：把"当前角度"和"这个手动测量的开合度"记为一个标定点；必须先 `start_cal`
- `end_cal`：按角度排序、检查重复角度，写 flash 并**立即生效**；至少需要 2 个点。失败（点数不够/角度重复）时固件**不退出标定模式**，也不会用半成品覆盖旧的标定表——旧标定继续有效，可以直接补点后再次 `end_cal`

对应的 HTTP 接口：`POST /api/serial/{index}/command`（body 为 `{"command":"start_cal"}` / `{"command":"opening_mm","value":91.5}` / `{"command":"end_cal"}`），`GET /api/serial/{index}/log?after=<seq>` 增量拉取固件的 `info`/`error` 反馈和实时角度。

**页面操作**（实时采集页"设备连接与端口"→对应编码器行下方的"夹爪标定"子面板）：
1. 点"开始标定"（同一个按钮，标定中会变成"退出标定并保存"）
2. 把夹爪开到一个已知宽度，用卡尺量出毫米数，填进"开合度 (mm)"输入框（步长 10），点"记录点"；至少两个不同角度重复这一步
3. 点"退出标定并保存"提交；面板下方日志区会实时显示固件的角度遥测、每次记录确认（"第 N 点：角度 X° → 开合度 Ymm"）和最终"标定已保存，共 N 点"或具体报错
4. 发现某个点录错了：点"重新标定"（对应 `start_cal`，固件端标定点计数清零，工作台侧也清空当页已显示的记录列表），从头补录——固件没有单点覆盖/删除命令，录错了只能整段重录，不能只改一个点

录制中或设备面板忙碌时整个标定面板会跟着其他设备控件一起禁用。

## 采集与标注

1. 确认头部标定、图像和 VIO 就绪，检查左右 cube 位姿；顶部“录制名称”输入框可自定义本次录制的名称（默认 `My_Capture`，只能含字母、数字、下划线、短横线），开始录制后目录名为 `<名称>_<时间戳>`，同名同秒冲突会自动加序号后缀。
2. 停录后进入“回放与标注”。录制记录下拉列表按时间倒序排列，尚未标注的录制会带“· 未标注”后缀；列表右侧“刷新列表”按钮之后另有“上一项/下一项”按钮，可在已停止的录制之间快速切换。播放、暂停、逐帧、倍速和拖动时间轴都会同步各路视频、3D TCP 与开合度。按空格播放/暂停，左右方向键逐帧，I/O 设置片段起止点；[ / ] 把当前片段的起点 / 终点移到播放头（播放头不动），B 把播放头之后最近的分隔点前移到播放头，Shift+B 把之前最近的分隔点后移到播放头。
   **标注方式**：回放页控制栏右侧可在「片段编辑」和「快速子任务」之间切换，两种方式都存到同一个 `segments.json`、照常导出。打开一条录制时自动用它已有的标注方式（带子任务节点的是快速子任务，旧方式的片段是片段编辑），还没标注的录制用上次选的方式（浏览器记住）。快速子任务标的录制不能直接切到片段编辑（片段编辑器不会同步子任务节点），要先「清空本条标注」；片段编辑有未保存的修改时也不能切到快速子任务。下面第 3 条是片段编辑，第 3b 条是快速子任务。

3. 设置片段起止时间、任务文本 task、子任务文本 subtask（可留空）和参与手臂（左手、右手、双手），添加或编辑片段后保存全部标注。片段不允许重叠；切换录制或关闭页面前提示未保存修改。“静止分段”按钮切出 task 级的动作片段（任务文本为空），供人工填写或作为预标注的输入；点击后会覆盖当前未保存的片段列表，保存前可点击“撤销静止分段”撤回。逻辑（`dataset.py` 的 `suggest_pause_segments`，静止检测移植自 main 分支 `auto_pause`）：

   | 参数 | 值 | 含义 |
   |---|---|---|
   | `DEFAULT_IDLE_LINEAR_SPEED_M_S` | 0.02 m/s | 单只手线速度阈值 |
   | `DEFAULT_IDLE_ANGULAR_SPEED_DEG_S` | 10 °/s | 单只手角速度阈值 |
   | `DEFAULT_IDLE_GRIPPER_SPEED_M_S` | 0.005 m/s | 夹爪开合速度阈值 |
   | `DEFAULT_IDLE_GAP_TOLERANCE_S` | 0.15 s | 停顿中允许的短暂抖动 |
   | `DEFAULT_IDLE_DURATION_S` | 2 s | 停顿至少这么长才算 task 之间的停顿 |
   | `DEFAULT_MINIMUM_SEGMENT_DURATION_S` | 1 s | 短于此的零碎动作丢弃 |

   1. 逐帧计算两只手的线速度、角速度和开合速度，三项都低于阈值算这只手静止；两只手同时静止且该帧位姿与全部视频有效，才算停顿（缺失或跳变数据不会被误判为停顿）。停顿中间短于 0.15 秒的运动视为抖动并入停顿。
   2. 停顿持续 2 秒以上视为 task 之间的停顿（操作者在复位现场，没有训练价值）：**不论多长，整段丢弃**。片段从动作开始的那一帧起、到动作结束的那一帧止，录制首尾的长停顿同样去掉。短于 2 秒的停顿（subtask 之间）留在片段内，由预标注模型切分。
   3. 短于 1 秒的零碎动作（如复位时碰到夹爪）丢弃；每段起止再收缩到段内第一 / 最后一个全部维度有效的帧，不超出录制时长。

   被丢弃的停顿不属于任何片段，导出时也不会进入数据集。以 `atom_action_set_1-1`（98 秒）为例，切出 5 段、保留 81 秒；`atom_action_set_2-1`（186 秒）切出 10 段、保留 142 秒。

   填写任务有交互引导：“动作片段”列表顶部的步骤条（生成片段 → 选择片段 → 填写任务 → 保存）高亮当前所在步骤，下面一行给出当前该做什么，进度条显示已填写比例。未填写任务的片段在列表中显示为橙色斜体“未填写任务”、在时间轴上显示为橙色虚线斜纹块；正在编辑的片段在列表和时间轴上用青色描边，回放光标所在的片段整行微亮并标注“播放位置”。静止分段后会直接打开第 1 段并聚焦任务输入框，输入任务后按回车即更新本段并跳到下一段未填写的片段；“下一段未填写 ›”按钮可随时跳转（会先保留当前已输入的内容）。若一条录制重复做同一个任务，可在任务框下点“把此任务文本也填到其余 N 段未填写片段”一次填完，提示栏可撤销。全部填写后“保存全部标注”按钮会闪烁提示；仍有未填写片段时点保存会被拦下并定位到第一段未填写的片段。

   时间轴下方“动作片段”旁有“分隔”和“合并”按钮。“分隔”在当前播放位置把所在片段切成两段（播放位置须离起止点至少 1 帧）：前段保留原片段的 task、subtask 和参与手臂，后段为空白（双手、未填写），并直接打开后段待填写。时间轴色块或片段列表上，普通点击打开编辑并选中一段，Ctrl（macOS 为 ⌘）点击增减选中，Shift 点击选中从上次点击到当前的连续范围，选中的片段有白色描边；选中两段及以上后点“合并 N 段”，合并为从最前一段起点到最后一段终点的一段，保留最前一段的属性。只能合并相邻片段，中间隔着未选中的片段会被拒绝。分隔和合并都可在提示栏撤销，正在编辑且未更新的片段需先更新；都要“保存全部标注”后才生效。

   “移动分隔点”（快捷键 B）把播放位置之后最近的分隔点前移到播放位置，按住 Shift 点击或按 Shift+B 则把之前最近的分隔点后移到播放位置：可以是相邻两段共用的边界（两段一起调整），也可以是孤立片段的起点或终点。移动后不能越过相邻片段的另一端（否则会吞掉整段，提示先合并），每段至少保留 1 帧；可撤销。

   删除片段：点选片段（Ctrl / Shift 可多选）后按 Del，删除选中的片段；没有多选时删除编辑区里打开的那一段。正在文本框里输入时 Del 只删字符。删除可在提示栏撤销，保存后生效。

   动作表：编辑区上方的“导入动作表”上传 JSON 或 CSV 格式的 task / subtask 词表，后端校验后保存为 `outputs/aruco-capture/_action_table.json`，所有录制共用；每次导入另存一份到 `outputs/aruco-capture/_action_tables/<时间>_<版本>.json` 留档，重新导入即替换当前表。格式见示例 `config/devices/x86-aruco/action_table.example.json` 与 `.csv`：
   - JSON：`{"version": "...", "tasks": [{"id", "text", "zh", "description", "subtasks": [{"id", "text", "zh"}]}]}`，`id` 只能用英文字母、数字和 `_ . -`，`text` 为标准英文说法，`zh`、`description`、`subtasks` 可省略；task id 不可重复，同一 task 下 subtask id 不可重复（不同 task 可复用同一 subtask id）。`version` 省略时取文件名。
   - CSV：表头 `task_id,task,task_zh,subtask_id,subtask,subtask_zh`，每行一个 subtask，同一 `task_id` 的后续行可省略 task 文本；`subtask_id` 为空的行只声明 task。UTF-8 或 Excel 中文系统另存的 GBK 编码都可读。

   **采集指导动作表**：`config/devices/x86-aruco/atom_action_set_collect_director.xls`（采集指导表原件，Excel `.xls`，不能直接导入）已转换为可导入的 `atom_action_set_collect_director.json`（推荐，版本 `atom-collect-director-v1`）和同内容的 `.csv`（带 BOM 的 UTF-8，方便在 Excel 里修改）。转换规则：
   - 表格的每一行是一个 task：`atom_action_set` 的 18 行记为 `a01`–`a18`，`demo_set` 的 3 行记为 `d01`–`d03`，id 形如 `a04_cup_left_to_right_left`；`text` 为人工补写的英文标准说法，`zh` 为原中文描述（描述本身不含手臂的，前面加“左手：/右手：/双手：”）。原表第 5、7 行描述为空，沿用上一行描述、换成右手。
   - 类别、手臂、注意事项和采集次数写进 task 的 `description`（如 `atom_action_set #4 · 类别：抓取与放置 · 手臂：左手 · 注意：杯子的开始位置、放置位置随机 · 采集 5 次`），在下拉选项上悬停可见，也会写进给预标注模型的提示里。CSV 没有 `description` 列，所以只有 JSON 带这些信息。
   - 原表没有 subtask 列，subtask 按描述拆到“对哪个物体、用哪只手、放到哪里”的单步动作（共 128 个），抓取与放置分开、带上位置或序号。例如：
     - 移动与开合：闭合、打开、向前、向后、向左、向右、向上、向下各一步；
     - 抓放杯子（`a04`–`a07`）：抓取桌面左侧的杯子 → 提起 → 搬到右侧 → 放在桌面右侧 → 松开并移开；
     - 翻转（`a11`）：左手抓取 → 左手翻转 → 放回原位，右手再重复一遍；倒扣（`a12`）按中间 / 左侧 / 右侧纸杯命名，不规定先后，原表要求“多多改变动作顺序”；
     - 毛巾（`a14`–`a16`、`d03`）：抓住两角 → 沿中线对折 → 松开 → 抓住上层两角 → 拉回展开 → 松开；
     - 堆叠（`a17`、`a18`）：一只手拾起第一个杯子并保持静止，另一只手依次拾起第二、第三个杯子叠上去；
     - 取杯（`d01`）：从堆栈顶部依次取出第一个……最后一个杯子，各自放在堆栈旁；
     - 叠塔（`d02_cup_pyramid`）：每个杯子的取出和摆放位置，按底层自左向右（桌面中央偏左、中央、中央偏右）、第二层左右、塔顶的顺序，共 12 步。

     其中有几处是按常见做法补的假设，需对照实际采集方式核对：`a08` 三个物体只写“放到另一个物体原来的位置”，不规定互换顺序；横向 / 竖向对折写成“近边叠到远边”“左边叠到右边”；`d03` 写成对折两次；`d01` 写成取出后放在堆栈旁。拆法如需调整，改 CSV 或 JSON 后重新导入即可。原表的 `prompt` 1/2/3 列为空，未转换。

   导入方法（二选一，导入一次即对这台采集机上的所有录制生效）：
   1. 网页：“回放与标注”页选中任一录制，在编辑区上方点“导入动作表”，选择 `atom_action_set_collect_director.json`（文件需在打开网页的这台电脑上，可从仓库复制）。成功后提示栏显示“已导入动作表 atom-collect-director-v1（21 个 task）”，task / subtask 输入框上方出现下拉框。
   2. 命令行（在仓库根目录执行，`<采集机>` 换成采集机地址，本机为 `127.0.0.1`）：

      ```bash
      python3 -c 'import json, sys; print(json.dumps({"filename": sys.argv[1].rsplit("/", 1)[-1], "content": open(sys.argv[1], encoding="utf-8").read()}))' \
        config/devices/x86-aruco/atom_action_set_collect_director.json \
        | curl -s -X POST http://<采集机>:8770/api/action-table -H 'Content-Type: application/json' -d @- \
        | python3 -c 'import json, sys; t = json.load(sys.stdin); print(t.get("error") or "已导入 %s：%d 个 task" % (t["version"], len(t["tasks"])))'
      ```

   导入后可用 `curl -s http://<采集机>:8770/api/action-table` 查看当前表；修改表格后重新导入会替换当前表，旧版本留在 `outputs/aruco-capture/_action_tables/`。

   导入后，task 和 subtask 输入框上方各出现一个下拉框：选中动作表条目时，文本框为空或仍是某条标准说法则预填所选条目的标准说法；已改写成自己措辞的文本保留不动。文本可以自由改写（同一动作用不同表达，用于训练语言理解），下拉框记录的是标准 id。subtask 下拉只列所选 task 下的条目。不选 task 即为表外动作，只填文本也能保存，但片段列表会标“表外”并统计“N 段未关联动作表”；片段引用的 id 已不在当前表中时同样标“表外”，下拉框保留该 id 并注明“当前动作表中已无”。“把此任务文本也填到其余未填写片段”会一并带上所选 task id。对应接口 `GET /api/action-table`、`POST /api/action-table`（请求体 `{"filename", "content"}`）。
   预标注（可选）：在有 GPU 的机器上单独运行推理服务 `insight_capture.vlm_service`（默认 Qwen3.8-27B-FP8，约 30 GB 显存，目前运行在 229（`10.198.1.229:8780`，RTX 4090 48 GB）；也兼容 Qwen2.5-VL-7B，约 17 GB。216 的 RTX 3080 10 GB 都放不下），采集服务通过 `ARUCO_ANNOTATION_URL` 指向它：

   ```bash
   # GPU 机器上，首次：建环境（固定版本见 deploy/vlm/requirements.txt）并取 FP8 内核，下载权重，复制配置后按本机修改 MODEL / PYTHON
   deploy/vlm/setup_env.sh --fetch-kernel
   uvx modelscope download --model Qwen/Qwen3.8-27B-FP8 --local_dir ~/Workspace/Qwen3.8-27B-FP8
   cp deploy/vlm/vlm.env.example deploy/vlm/.env
   deploy/vlm/vlm_service.sh start    # 后台启动，加载并预热后返回；另有 stop / restart / status / logs / run
   # 采集机上：写入 deploy/aruco/.env 后重建容器
   echo ARUCO_ANNOTATION_URL=http://10.198.1.229:8780 > deploy/aruco/.env
   docker compose -f deploy/aruco/compose.yml up -d
   ```

   - **服务地址**：回放页预标注栏的“服务设置”可直接修改推理服务地址（主机与端口，如 `10.198.1.229:8780`，可省略 `http://`），点“保存并测试”立即生效并显示能否连上，保存在 `outputs/aruco-capture/_annotation.json`；页面上保存过之后以它为准，`ARUCO_ANNOTATION_URL` 只作为从未设置时的默认值。清空地址即停用预标注。推理服务自身的监听端口由 GPU 机器上 `deploy/vlm/.env` 的 `PORT` 决定，两边需一致。
   - **录制结束自动静止分段**：每次停止录制后，后台先按“静止分段”的规则（同一组分段参数）切分，结果存为这条录制的草稿 `segments_draft.json`（`source: pause`，任务待填写）；打开还没有标注的录制时自动载入这份草稿，预标注栏显示“静止分段草稿 N 段”。推理服务可用时随后进行模型预标注，用带任务文本的草稿替换它。一键预标注的“只处理缺失”把只有静止分段草稿的录制视为尚未预标注。
   - **只在服务可用时运行**：每次停止录制后，后台用几秒超时探测一次服务的 `/health`；没配置地址或连不上就直接跳过（日志一行 `pre-annotation skipped`），不重试、不影响录制和保存，照常手动标注。服务后来才启动的录制，可在回放页点编辑区底部的“预标注”补跑。预标注一次只跑一条（排队），不阻塞开始下一次录制。
   - **流程**（`preannotate.py`）：
     1. 静止分段切出 task 级的动作段（见上，复位停顿丢弃）。
     2. 认 task：把全部动作段按约 1 帧/秒（最多 200 帧）送给服务的 `/v1/task`，模型从动作表中选出整条录制的 task，并写一句改写的英文说法。
     3. 切 subtask：每个动作段按头部相机画面、最长边 448 像素送给 `/v1/segments`，帧率按每次请求 32000 个视觉 token 的上限定（最高 12 帧/秒，40–45 秒的窗口正好用满；32k 在 RTX 4090 48 GB 上显存峰值约 45 GB），提示里给出所选 task 的 subtask 列表、采集说明以及“subtask 通常按列出顺序执行并整组重复”，模型输出带起止时间的 subtask 片段；超过 45 秒的动作段按 40 秒窗口（重叠 5 秒）切开，重叠部分各取一半。
     4. 位姿修正：片段起止吸附到 0.75 秒内最近的运动起止点（两只手任一在动即算运动）；参与手臂按位姿判断（某只手的运动时间不到另一只手的 30% 记为单手，否则双手）；`move_left/right/forward/backward/up/down` 与 `close_gripper/open_gripper` 这类 subtask 用重力对齐坐标系下的位移方向（取有效帧、5 帧中值滤波后偏离起点最远处，需 ≥ 3 cm）和开合度变化（≥ 2 cm）校验，不符的标为存疑并写明位姿显示的方向。
     5. 补满：每个静止分段区间都被草稿片段完整覆盖。模型没覆盖到的时段（≥ 0.3 s）单独成段，短于 0.3 s 的空隙并入相邻片段；没覆盖的时段，以及模型给不出 task 或 subtask 的片段，task / subtask 都写为 `other`（不关联动作表 id），并标为存疑（“不确定或无法标注，标为 other”）。`atom_action_set_3-1_20261104_110448` 上 5 个区间共 117.2 s 覆盖 100%，81 段中 30 段为 other。
     模型写成中文的文本会被丢弃，id 缺失但文本与标准说法一致时自动补上 id；录制没认出 task 时，所有片段标“未确定 task”。
   - **草稿**：结果写入录制目录的 `segments_draft.json`：顶层 `task`（task_id、改写说法、中文概括），每段带存疑原因 `flags`；从不覆盖 `segments.json`。存疑包括：模型输出无法解析、未能匹配动作表、id 不在所选 task 中、文本为中文、位姿与 subtask 不符、模型未切分出子任务（整段保留）、推理请求失败等。
   - **效果**（Qwen3.8-27B-FP8，4090，以位姿推出的动作作参照，只能评估“移动与开合”类 task）：`atom_action_set_1-1`（98 秒，33 个动作）用时 119 秒，task 认对，subtask 准确率 64%，边界误差中位数约 0.13 / 0.24 秒（起 / 止），35 段中 14 段存疑且都指向真实问题；`atom_action_set_2-1`（186 秒，68 个动作）用时 201 秒，task 认对，subtask 准确率 72%，边界误差约 0.17 / 0.30 秒。旧做法（0.8 秒停顿切段后逐段识别）在 1-1 上约三分之一正确。换用 Qwen3.8 而不是 Qwen2.5-VL-7B，是因为 7B 常把夹爪上的标记方块当成被操作的物体、改写多半照抄标准说法。服务启动时先用合成画面推理一次做预热（首次在一台机器上编译 GPU 内核约 1.5 分钟，之后有缓存），预热完 `/health` 才应答。Qwen3 系列关闭思考模式，模型被要求 task / subtask 都写成以动词开头的英文祈使句。
   - **前端确认**：编辑区的预标注栏显示服务与草稿状态；“预标注 / 重新预标注”按钮与“静止分段”“添加片段”并排在编辑区底部，“保存全部标注”单独靠右。打开一条还没有任何标注的录制时自动载入草稿（未保存，可撤销）；已有标注时可点“载入草稿”替换。预标注栏显示识别出的 task；存疑片段带红色“存疑”标签（悬停看原因）；打开片段并“更新片段”即视为确认、清除存疑标记。保存时只写人工确认的字段，导出流程不变。
   - **模型逐段标注**：自己切好分段后，点编辑区底部“模型逐段标注”，分段起止不动，由模型填写 task / subtask。有 Ctrl / Shift 选中的片段时只标选中的（覆盖原内容），否则只标还没填写的。task 依次取：页面上多数片段已选的 task → 这条录制模型草稿认出的 task → 用整条录制的全部动作段让模型认。相邻片段（总跨度 ≤ 45 秒、间隔 ≤ 10 秒）放在同一段视频里一起标，模型能按先后顺序判断第几个、第几轮，紧挨在前面的已标注片段作为上文。结果带“模型逐段标注，待确认”和把握分，进入复核队列；可撤销。接口 `POST/GET /api/sessions/<录制名>/label`，推理服务 `POST /v1/label`。
   - **中文转英文**：片段里有中文的 task / subtask 时，编辑区底部出现“中文转英文（N 段）”，由模型改写成英文祈使句，含义与动作表一致时同时对上 task_id / subtask_id；相同的文本只送一次。正在编辑的片段输入了中文时，任务框下方出现“把本段的中文转成英文”，转完确认后点“更新片段”。没转成的保留原文并标存疑。接口 `POST /api/annotation/translate`，推理服务 `POST /v1/translate`（纯文本，不送画面）。
   - 接口：`GET /api/annotation/service`（服务配置与健康状态）、`POST /api/annotation/service`（请求体 `{"url"}`，修改地址）、`GET /api/sessions/<录制名>/draft`（草稿与任务进度）、`POST /api/sessions/<录制名>/draft`（手动预标注，服务不可用时报错）。推理服务本身：`GET /health`、`POST /v1/task`、`POST /v1/segments`（请求与返回见 `insight_capture/vlm_service/server.py` 开头）。

4. 采集质量（各维度有效率、缺失时段、20 维详细统计、可导出片段/帧数）显示在“回放与标注”页下方，跟随当前选中的录制；点击缺失区间回到相应时刻检查；预估和最终导出共用有效区间计算。

   质量统计范围（右上角切换）：默认“全部分段”，只统计当前分段（含未保存的修改、载入的草稿）覆盖的时间，分段之外的空档不计入；“固定分段”只统计选定的一段（下拉切换，或在“各分段质量”列表里点击），“全部视频”即整条录制（含 20 维详细统计）。分段范围下另列“各分段质量”：每段的完整有效率和最低的维度，点击即固定到该段并跳到其起点。分段内的有效率由整条录制的缺失时段按分段裁剪后计算。“处理与导出”页同样显示这一质量板块，录制列表每行的“查看质量”载入该录制。没有分段时只能看全部视频。

   **批量处理**（“回放与标注”页录制选择栏下方）：
   - “全部离线重算”：对所有已停止的录制依次离线重算；默认“只算尚未重算的”，勾掉则全部重算。可勾“快速模式”（见下文离线重算一节）。进度、跳过与失败条数显示在按钮旁。
   - “全部预标注”：推理服务可用时，为录制排队生成预标注草稿；默认“只标尚未标注的”（跳过已有标注或草稿的录制）。完成后逐条打开录制即会自动载入草稿，人工核对后保存。
   - 编辑区底部的“静止分段参数”可修改最短停顿时长、静止线速度 / 角速度 / 开合速度上限、停顿内允许的短暂运动和最短片段时长（各有取值范围，“恢复默认”还原），保存在 `outputs/aruco-capture/_segment_settings.json`，所有录制共用；“静止分段”按钮和预标注都按这里的参数切分。接口：`GET/POST /api/segment-settings`、`GET/POST /api/pose/recompute-all`（请求体 `{"only_missing", "fast"}`）、`POST /api/drafts/run-all`（`{"only_missing"}`）、`GET /api/drafts`。

3b. 快速子任务（「标注方式」选「快速子任务」）：
   - 「子任务表」所有录制共用（存在 `outputs/aruco-capture/_subtask_table.json`）：一个任务名，加最多 9 个子任务，「新建子任务」依次编号 1、2、3…；删掉一个，后面的编号往前挪。改名、删除只影响之后的标注，已经标好的录制保存的是当时的名字。
   - 一条录制里可以连着录好几遍，标成好几个 episode，每个 episode 是一串子任务，导出时各自是一个 episode。
   - 按键（拖完进度条直接按，焦点留在进度条上也行；在名字输入框里打字不算）：**空格**在当前位置开始一个新 episode，已经标好的 episode 都保留（起点不能落在已标的 episode 里面；刚按的起点还没标子任务时再按空格，就是把起点挪到这里）；**1–9** 作用于当前位置之前最近的那个 episode：把它最后一个节点到当前位置记为这个编号的子任务，当前位置成为它的新节点，和上一段同号就是把上一段延长（不能跨进别的 episode）；**Backspace** 或 **Ctrl+Z** 回退一步，可以一直退，删除、清空也能退回来（每条录制各自一份，页面不关就一直在）；**P** 播放/暂停；← → 逐帧。节点按录制的采样网格取整。
   - 每按一次自动保存到这条录制的 `segments.json`（右上角显示「保存中…/已保存/保存失败」），只有起点、还没标子任务的 episode 不保存；切换录制前会先等保存完。时间轴上每段子任务一个色块，色块上是编号和名字，琥珀色粗线是 episode 起点，白线是节点，虚线框是现在按数字会标上的那一段；点色块或列表里的一行跳到它的起点。列表按 episode 分组，每组可以单独「删除」，「清空本条标注」删掉这条录制的全部 episode。
   - 以前用「动作片段」方式标的录制照常显示、照常导出；在这样的录制上按空格会先确认，清掉后也能按 Backspace 撤回。快速子任务模式下不显示片段编辑、静止分段和预标注草稿，草稿也不自动载入；切回「片段编辑」照常可用。

工作台使用深色布局，左手蓝色、右手橙色。实时页显示输入接收频率、相机/VIO/内外参状态、cube 标记与重投影误差、TCP 坐标和串口开合度。无数据时明确显示等待或无效，不填充演示数值。

3D 轨迹使用仓库已有 Babylon.js，在本地提供资源，网页无需访问 CDN。支持旋转、平移、缩放、适配、俯视/正视/侧视和全屏；坐标单位米，网格间距 0.1 m，TCP 附带 XYZ 朝向轴。无效帧和超过 0.3 秒的间隔会断开轨迹。实时轨迹保留约 4 分钟、最多 2400 次观测，开始新录制或 VIO 重置时清空旧参考系轨迹；离线回放显示整次录制轨迹，长录制只抽稀绘制点，不改变原始数据和 QC。

视频预览为按需 JPEG，实时界面最高约 5 次更新/秒；回放拖动时间轴时，3D 轨迹光标和左右手 TCP/开合度会**立即**按拖动位置更新（`review.rows` 已整个加载在浏览器内存里，纯本地数组查找，不受视频影响）；视频画面仍按浏览器实际请求与解码速度显示，快速拖动时可能滞后于当前光标位置几帧，不能把网页视频显示速率当作输入帧率。采集和导出使用原始输入与配置采样率。

原始数据位于 `outputs/aruco-capture/<名称>_<时间戳>/`：

- `capture.sqlite3`：图像载荷、头部 VIO、左右 TCP 检测及串口原始数值。ROS 回调只排队，写盘和检测在一个独立线程。
- `session.json`：配置、标定、参考变换、时长及错误记录。
- `segments.json`：人工确认的时间范围、任务文本及 `hands` 参与手臂；旧标注默认 `both`。子任务标注每个 episode 一段，多一个 `subtasks`（各节点的 `end_s`、编号 `index`、名字 `text`，最后一个节点就是这段的 `end_s`），各段按时间排列、互不重叠（可以首尾相接）：

  ```json
  [{"start_s": 7.05, "end_s": 18.0, "task": "叠毛巾", "hands": "both", "subtask": "", "task_id": "", "subtask_id": "",
    "subtasks": [{"end_s": 12.3, "index": 1, "text": "铺平"}, {"end_s": 18.0, "index": 2, "text": "左边折到中间"}]},
   {"start_s": 25.0, "end_s": 33.5, "task": "叠毛巾", "hands": "both", "subtask": "", "task_id": "", "subtask_id": "",
    "subtasks": [{"end_s": 29.0, "index": 1, "text": "铺平"}, {"end_s": 33.5, "index": 2, "text": "左边折到中间"}]}]
  ```
- `quality.json`：全录制预期时间轴上的有效帧占比。

导出统一走“累加导出到统一数据集”（见下一节），不再单独导出到每次录制自己的子目录。

停录会排空已入队的数据并提交数据库。异常中断的会话保留原始 SQLite，首版不自动恢复或导出未正常结束的录制。

页面报「录制 … 的数据库文件损坏（database disk image is malformed）」：这条录制的 `capture.sqlite3`（或离线重算结果 `pose_offline.sqlite3`）坏了，常见原因是录制时断电、TF 卡出错，或文件没拷完整。在仓库根目录 `sudo python3 deploy/aruco/check_recordings.py` 检查全部录制（后面写名称只查那几条），`sudo python3 deploy/aruco/check_recordings.py --repair 名称` 修复：不经过已坏的索引结构，逐页读出每一行完好的数据（行号、时间、内容都不变）写成新文件，校验通过后换上，原文件改名 `capture.sqlite3.malformed` 留作备份；结果列出每路数据剩多少行、最大断档在哪，坏掉的页上的行救不回来。坏卡会把写丢的块读成卡上以前的旧数据，文件里就混进别的录制的页：每路数据的源时间戳减录制时间在一条录制里几乎不变，对不上的整页丢掉（没有带时间戳的行要和前后的行时间接得上）；行都是追加写的，一行的溢出页必定连号，不连号的行也丢掉；JPEG 要以结束标记收尾。图像帧最后 4 KB 正好被旧数据里同样位置的一页换掉的，文件结构上分辨不出来，可能有少量帧底部花屏。写入中断留下的 `-journal` / `-wal` 先交给 SQLite 自己处理，处理完就好的不再逐页救。坏的是 `pose_offline.sqlite3` 时把它移开，在页面上重新离线重算。修复要有和原文件差不多大的空余空间；修的时候这条录制不要在页面上导出或离线重算。

## 位姿与有效性

每次录制以**第一帧能够与头部 VIO 同步的 RGB 所对应的 VIO 跟踪帧位姿**建立固定参考系（配置名 `head.imu_frame`；`camera_imu_optical` 不等于物理 `camera_imu`）。双臂共用该参考系；不同录制的原点独立。

```text
T_reference_TCP = inverse(T_world_IMU_start)
                × T_world_IMU_at_image
                × T_IMU_RGB
                × T_RGB_cube
                × T_cube_camera_center
                × T_camera_center_TCP
```

**夹爪轴约定（2026-12-03 起）**：`capture.json` 的 `tcp.*.rotation_xyzw` 为 `[0.7071, 0, 0, 0.7071]`，即在 cube 坐标轴上绕 x 轴逆时针转 90°：手指朝前时 x 朝右、y 朝前、z 朝上（之前是单位阵：x 右、y 下、z 前）。位置不变，只是旋转换了约定，和遥操作的 `rotate_to_model` 一致，两种采集的 6D 旋转可以直接比较。离线重算用录制自己 `session.json` 里的 `config.tcp`，旧录制保持旧约定；导出时坐标系说明带上这个旋转，旧约定的数据集不能累加新约定的录制（反之亦然）。世界坐标系仍是上面的重力参考系（原点在第一帧的 VIO 跟踪帧，z 朝上，y 是头部光轴的水平方向，x 朝右），遥操作头部原点由物理 IMU 安装公式确定；两者转入 W 时通过外参补偿原点差异（见「遥操作采集」）。

头部 VIO 在图像源时间戳处插值，不外推；其累计漂移不会被 cube 定位消除。检测到头部时间回退或大幅 VIO 跳变后，本次录制后续位姿标为无效，须停止并重新录制。

**固定相机模式（不使用 VIO）**：实时采集页顶部"使用 VIO"开关默认启用；头部相机刚性固定、不会移动时可以关闭（录制中不可修改，停止后才能切换，下次开始录制起生效，设置写入 `_devices.json` 持久化）。关闭后：
- 开始录制不再要求 Insight9 发布 VIO 话题或 VIO 数据新鲜，只要求 RGB、CameraInfo 和 IMU→RGB 外参就绪。
- 位姿计算把 IMU 坐标系当作与世界坐标系重合（固定不变），上面公式里的 `T_world_IMU_start`/`T_world_IMU_at_image` 都退化成单位阵，cube 位姿完全相对这个固定相机计算，不再有 VIO 漂移或外推误差。
- 即使 VIO 话题实际仍有数据（只是没被使用），其跳变/重置也不会触发"VIO 重置，请停止后重新录制"——这个判断只在开关开启时生效。
- 热插拔看门狗（见下一节）判断"是否失联"时也会跳过 VIO 新鲜度，只看图像话题，避免固定相机场景下因为 VIO 永远不新鲜而误判。

**桌面坐标系（桌面码）**：capture.json 的 `"table_marker": {"enabled": true, "id": 0, "size_m": 0.15}`，用和 cube 同一本字典（`DICT_4X4_50`）里不和 cube 重复的一个码，平放在桌上。打开后参考系换成桌面坐标系：原点在码的黑色方块中心，z 沿重力朝上，x 是码的上边（角点 0→1）投到水平面上的方向，y = z × x。码不动，不同录制就是同一个坐标系，不管头部相机放在哪。打印用 `docs/table_marker_id0_150mm.pdf`（ID 0、黑色方块 150 mm，打印选实际大小，打印后量一下页面上的 100 mm 刻度；`size_m` 是黑色方块的边长）。

```text
T_table_TCP = inverse(T_world_table) × T_world_IMU_at_image × … （其余同上）
T_world_table：原点 = 码中心，z = 世界 z（重力朝上），x = 码 +x 边的水平投影
```

- 每一帧看到码时得到它在 VIO 世界里的一个样本（`table_marker.py`）：红外双目时中心由左右图四个角点三角化（深度来自视差，不受检测角点整体往里缩的影响），方向由左图 PnP（IPPE_SQUARE）；RGB 时中心和方向都由 PnP。双目的中心和方向都不用 `size_m`，三角化顺便量出码的实际边长（`side_mm`），和 `size_m` 差得多说明设置或打印比例不对（只影响 RGB 定位）。四个角点不像一个正方形的投影（IPPE_SQUARE 拟合后的重投影 RMS 超过 0.4 px，双目时左右图任一张）的帧跳过不用：通常是码被挡住一角，角点被拉偏。样本取中位数中心（先丢掉离中位数超过 5 mm 或 3 倍稳健标准差的），x 方向取各帧水平投影的平均。渲染测试（码在 0.76 m 外、斜看 36°）：80 帧里有 19 帧右图被 cube 的边挡住一角（重投影 0.49–2.3 px，这些帧的中心偏 2–8 mm），跳过后原点误差 1.2 mm，朝向误差 0.05°，两手 TCP 相对真实桌面坐标系的误差中位 0.3–0.5 mm。
- 实时：页面「桌面坐标系」勾上后，画面里看到码约 1 秒（20 个可用帧）自动标定，就绪面板「桌面码」显示离相机距离、散布和双目量出的边长；标定中有帧被跳过时显示「跳过 n 帧：角点偏离正方形 … px > 0.40，可能被挡住一角」，把挡住码的东西拿开即可；标定好之后实时轨迹和 TCP 卡片改用桌面坐标系（轨迹清空重来）。VIO 重置后标定作废，自动重新标定；码挪过或相机动过点「标定桌面码」。本机录制开始时如果当前 VIO 已标定，这条录制就用桌面坐标系（`session.json` 的 `reference_frame`、`table_marker`）。录制中不能切换或重新标定。
- 离线重算：开着桌面坐标系录的录制（`session.json` 的 `config.table_marker`），重算时用整条录制里所有看到码的帧重新求一次桌面坐标系（板子录的录制都靠这一步），结果写进 `session.json`（`reference_frame`、`reference_from_vio_world`、`table_marker`：用了多少帧、散布、离相机距离、码的倾斜），并在回放页「离线结果」后面显示；本机录制的实时参考系另存为 `live_reference_from_vio_world`，用作补帧的实时位姿也换算到桌面坐标系。整条录制都没有可用的帧就保持原来的参考系，页面上显示「桌面码 ID … 没用上（原因），仍用重力参考系」。回放页 3D 视图左下角显示「桌面坐标系」或「录制参考系」。

单面标记允许定位：IPPE 候选先通过深度及重投影检查，误差接近时参考近期全局 cube 位姿选择，再检查运动跳变。没有时间先验的首帧和遮挡后重现仍有平面多解风险；不把低重投影误差当作精度证明。标记不可见不保持上一帧作为有效位姿。

左右手 TCP 卡片 `valid: false` 时附带的 `reason` 精确到具体在哪一步失败，不再笼统显示"未检测到"：

| 阶段 | `reason` | 前端文案 |
| --- | --- | --- |
| 一个 marker 都没看到 | `marker_not_detected` | 未检测到 cube |
| 看到了但不够数量要求 | `not_enough_markers_visible` | 可见标记数量不足 |
| `solvePnP`/`solvePnPRansac` 本身失败 | `pnp_solve_failed` | 位姿求解失败 |
| RANSAC 内点比例太低 | `low_inlier_ratio` | 内点比例过低 |
| 多面校正模式下有效面不够 | `insufficient_face_support` | 有效标记面不足，几何不稳定 |
| 点集几何退化（近似共面） | `degenerate_geometry` | 标记共面/退化，无法求解 |
| 解出来的深度超出合理范围 | `depth_out_of_range` | 推算深度超出合理范围 |
| 重投影误差超阈值 | `reprojection_too_high` | 重投影误差过大 |
| 与上一帧相比位姿跳变过大 | `pose_jump` | 位姿跳变，当前帧无效 |
| 头部 VIO 被重置（时间回退/大跳变） | `head_vio_reset` | VIO 重置，请重新录制 |
| 缺少同步 VIO 或内外参未就绪 | `missing_head_pose_or_calibration` | 缺少同步 VIO 或标定 |

前 8 个来自 `cube_markers.py`/`pose.py` 的 `_solve_target()`（`MultiCubeMarkerEstimator.last_reasons`，跟主 Dashboard 共用同一套检测代码，纯附加字段，不影响主 Dashboard 现有调用），后 3 个是 `pose.py` `observe()` 里已有的录制级判断。

RGB/串口跨设备同步首版使用**主机接收时间**最近邻，默认容差 40 ms；保留 ROS 源时间戳供检查。它不是硬件同步，USB 缓冲、串口延迟及链路抖动要等具体设备到位后实测。队列溢出有计数，所有缺失时间段仍计入 QC 分母。同一张源图像最多对应一个有效输出帧，不把重复补帧计作新的有效采样。

状态为 `[left_10d, right_10d]`，每臂 `xyz + rotation_6d（旋转矩阵前两行）+ width_m`。导出只要人工标注范围内的帧，每个标注的 episode（或旧方式的一个片段）导出成一个 episode，不会被切开：从范围内第一帧到最后一帧「全部配置视频、双臂位姿、开合度同时有效」的帧为止，开头和结尾的无效帧去掉（只有一边有数据，没法插值）；中间的无效帧插值补上——每只手的位置和开合度在这只手前后最近的有效帧之间线性插值，姿态用球面插值（slerp），缺的相机画面用这路相机时间上最近的一帧——这些帧的 `valid.frame` 记为 false（原来全是 true）。子任务标注的录制每个 episode 只导出它的起点到最后一个节点之间，没被 episode 覆盖的部分不导出，每一帧的 `task_index` 指向它所在子任务的名字（节点那一帧算下一个子任务），episode 的 `tasks` 是用到的子任务名，`parent_task` 是任务名，`subtask_spans` 是各子任务的编号、名字和在原录制里的起止时间（JSON 文本）；导出图像「子任务结束帧」取当前子任务结束时刻的画面。没有子任务的旧片段：每帧提示词是片段的任务文本，`parent_task` 同任务文本，`subtask_spans` 为 `[]`。`action` 是下一采样时刻的绝对状态；区间最后一帧只作为动作目标，不单独输出训练行。每个 episode 至少三帧（两行训练数据）。回放页质量区的「可导出帧」显示按已保存标注会导出几个 episode、其中几帧要插值。

按单次录制导出，不包含自动语义标注、自动任务切分、训练任务、多用户权限、云服务和发布升级。参与手臂仅作为语义元数据写入 episode 的 `participating_hands`，两只手照样都要有数据（无效的部分按上面的规则插值）。质量报告、3D 轨迹和回放使用同一套对齐数据。

## 遥操作采集

“实时采集”页右上的“采集方式”在 **手持 UMI** 和 **遥操作** 之间切换（录制中不能切换，设置写入 `outputs/aruco-capture/_devices.json`，重启后保持）。两种方式的相机完全一样；遥操作时位姿、夹爪开口和关节角不再来自 cube 和编码器，而是来自机械臂：优先由采集系统**直接读取 Marvin 控制器**，读不到时用 `TJ_teleoperation_pico` 转发的状态流。

**直读控制器**（`marvin.py`，配置在 `capture.json` 的 `teleop.marvin`）：控制器每 1 ms 把状态用 UDP 发到最近一次连接它的客户端的 4730 端口（厂商 SDK 写死的本地端口），没有客户端运行时也照发。在 229 上，采集容器用原始套接字在机械臂网卡（自动找通往 `192.168.1.190` 的网卡，实际是 `enxec1ac33ebd04`）上收这些包的副本：**不连接、不发包、不占 4730**，遥操作程序照常运行。需要 root 或 CAP_NET_RAW（容器默认有）。

- 状态包（`FX` + SDK 的 `DCSS` 结构，约 920 帧/秒，控制器本身约 8% 的帧不发出）：两臂实测关节角、关节指令、状态码与错误码；按内核收包时刻打时间戳。
- 指尖位姿由实测关节角正解得到：DH 参数取自 `ccs_m6_40.MvKDCfg`，指尖 168 mm，基座在 W 中的位置来自 `TJ_teleoperation_pico` 的 `robot.json`/`teleop.json`，与遥操作程序 `state_stream` 的算法一致（测试中逐元素对过）。
- 夹爪开口取自 485 透传回来的电机应答（`CH` + `DDSS`，A 臂通道 1、B 臂通道 2，CAN id 1/17、2/18，DM4310 MIT 应答）。电机只应答发给它的指令：遥操作程序驱动夹爪时，它自己的指令和 30 Hz 反馈轮询就会引出应答；录制里没有应答时，导出改用状态流里的开口。
- **夹爪状态查询**（`teleop.marvin.query`）：遥操作程序没运行时，采集系统以 20 Hz 给两个夹爪发 Damiao 状态查询（CAN id `0x7FF` + 电机 id + `0xCC`，按 SDK `set_485_data` 的格式发到控制器 4729 端口），电机不动、不需使能就回一帧反馈，页面因此随时能看到开口。只有同时满足三条才发：控制器正在向本机发状态（否则它的客户端在别处）；本机 4730、63901 端口都没人占（遥操作程序 / SDK 客户端一启动就占，早于它操作夹爪）；最近 3 秒没看到其他程序向控制器发包。任一条不满足就停发，所以遥操作期间不会和它自己的夹爪指令混在一起（它判断指令是否送达时，会把任何一帧夹爪应答当作确认）。实测（2026-12-01）应答率左 74%、右 93%，丢的部分在 485/CAN 一侧。
- 录制时直读状态按 `record_hz`（250 Hz）存成 `robot/marvin` 记录，夹爪应答逐条存成 `robot/gripper`；导出时有直读记录就用直读记录，质量报告的 `teleop.robot_source` 为 `controller`。
- 控制器只发给最近一次连接它的机器：遥操作程序在别的电脑上运行时，229 收不到直读数据，自动退回到状态流。

遥操作程序的状态流此时只负责手柄 Y 键录制请求和阶段显示，以及直读不可用时的后备。

**状态流协议（v1）**：遥操作程序以约 100 Hz 往采集机 `UDP 63950`（`capture.json` 的 `teleop.port`）发 JSON：

```json
{"v": 1, "seq": 123, "t_ns": 1764470000000000000, "frame_serial": 456,
 "stage": "PAUSED|ARMED|RUNNING|HOMING",
 "arms": {"left": {"joints_deg": [7 个], "cmd_joints_deg": [7 个] 或 null,
                   "tip_W": [[4×4 齐次矩阵，米]],
                   "gripper": {"cmd_pct": 0-100, "q_rad": 电机角, "torque_nm": 力矩, "feedback_age_s": 反馈时延}},
          "right": {同上}},
 "record_request": {"id": 7, "action": "toggle"} 或 null}
```

- `tip_W`：指尖（法兰前 168 mm，与 229 上 openpi 部署的 `tool_kine_params` 一致）在遥操作公共坐标系 W 下的位姿：X 右、Y 前、Z 上，原点在两臂基座中点。
- 采集系统再右乘每条臂的 `rotate_to_model`（内旋 x-y-z 角度），使夹爪轴向与手持 UMI 一致。2026-12-03 起两手都是 `[90, -90, 0]`：手指朝前时 x 右、y 前、z 上，和手持 UMI 的新约定（见「位姿与有效性」）相同；之前是取自 229 `openpi_dm/configs/deploy/inference.local.json` 的左 `[90, 90, 0]`、右 `[-90, -90, 0]`，两手绕 x 差 180°，和 UMI 也差约 175°。旧录制的 `session.json` 里存着当时的值，导出照旧。**注意**：用新约定数据训练的模型，openpi 部署配置里的 `rotate_to_model` 要改成同样的值。
- **头部坐标系**：位姿最后从 W 换算到头部坐标系，轴向与手持 UMI 的重力参考系一致，但原点需用外参区分：遥操作原点在录制第一帧（能和 VIO 同步的那一帧）时头部 IMU 的位置（按用户给定的安装偏移计算），z 朝上，y 水平朝前，x 朝右。Insight9 装在两自由度云台上（pan 绕竖直轴，tilt 绕水平轴，相机竖装），跟随操作员头部转动，所以 IMU 的位置随云台转角变化：
  - IMU 在 W 里的位置（mm，2026-12-04 用户给定，2026-12-08 确认第三段随云台转）：记 pan 为 α（+ 向左）、tilt 为 θ（+ 向上），三段相加：原点到支点 `(0, 69.75, 117.25)` + 连杆偏移 `75 (sinθ sinα, −sinθ cosα, cosθ)` + 相机连接点到 IMU 偏移 `Rz(α) Rx(θ) (−12.46, 8.60, 9.87)`。IMU 固定在相机机身上，所以第三段和连杆一样跟着云台转（先绕 x 轴 tilt，再绕 z 轴 pan；`(−12.46, 8.60, 9.87)` 是云台 0/0 时的值）。θ = α = 0 时 IMU 为 `(−12.46, 78.35, 202.12)` mm；低头 40° 为 `(−12.46, 130.9, 176.7)`，平视左转 60° 为 `(−13.7, 63.3, 202.1)`。最初写法是第三段不转、直接加在 W 里：`(75 sinθ sinα − 12.46, 78.35 − 75 sinθ cosα, 127.12 + 75 cosθ)`，常见姿态下差 5～16 mm（平视转头时 IMU 根本不动）。
  - 参数在 `capture.json` 的 `teleop.head_frame`：`pivot_W_mm = [0, 69.75, 117.25]` 是真实支点，`imu_up_mm = 75` 是连杆长度，`imu_forward_mm = 0`，`camera_to_imu_W_mm = [−12.46, 8.60, 9.87]` 是云台 0/0 时相机连接点到 IMU 的偏移，`camera_to_imu_turns = true` 让它随云台转（`false` 是最初那种直接相加）。旧录制中只有合并后的 `pivot_W_mm`、没有 `camera_to_imu_W_mm` 时，仍按原参数计算，避免重复添加偏移。
  - α、θ 取录制第一帧时云台舵机回读的实测角：TJ_teleoperation_pico 2026-12-04 起在状态包里带 `"gimbal": {"pan_deg", "tilt_deg", "target_pan_deg", "target_tilt_deg", "age_s", "error"}`（头部角，pan + 向左、tilt + 向上，20 Hz 回读）。坐标轴：z 朝上，y 是相机朝向的水平方向（W 的 y 绕 z 转 α），x 朝右。没有这个字段的录制（旧版 pico）θ 取第一帧头部 VIO 的光轴俯仰角、α 取 0。导出报告 `pose_trajectory.head_frame` 写明来源（`source`: gimbal / vio）。
  - **录制时记下头部位姿和云台角**（2026-12-08 起，要 pico 带 `gimbal` 字段）：每个新的舵机读数（约 20 Hz）写一行 `kind='robot', name='head'`，`t` 是舵机读数的时刻（收到时间减 `age_s`），payload 为 `{"pan_deg", "tilt_deg", "target_pan_deg", "target_tilt_deg", "age_s", "error", "imu_W_m", "W_from_pose_rotation", "W_from_pose_m"}`：`imu_W_m` 是按上面公式算的物理 IMU 在 W 里的位置；`W_from_pose_rotation` 是 Insight9 的 VIO 跟踪帧（`camera_imu_optical`：x 沿竖装图像向下、y 向左、z 光轴）在 W 里的朝向，即 `Rz(α) Rx(θ) · R0`，云台 0/0 时 `R0` 的三列是 W 的 `(0,0,−1)`、`(−1,0,0)`、`(0,1,0)`（用 12-03 的 a03 录制的 VIO 核对过：x、z 两列随低头转、y 列保持水平）。完整的 `W ← 跟踪帧 = [R | imu_W_m − R·t]`，t 是 `session.json` 的 `camera_frames.pose_from_imu` 里物理 IMU 在跟踪帧中的位置；录制时已知这个外参就直接存在 `W_from_pose_m`。所以录制之后随时能按云台角恢复头部相机在 W（或头部坐标系）里的位姿，不依赖 VIO。
  - 导出：第一帧云台角优先取 `robot/head`，没有再取状态包里的 `gimbal`，再没有用 VIO 俯仰；两个读数之间（≤ 0.15 s）线性插值。遥操作数据集的 `observation.head_pose` / `observation.gravity` 现在也有值：每个头部帧时刻按云台角算出的头部 RGB 相机位姿（导出坐标系里：头部坐标系，或选了机器人基座时的 W），以前遥操作这两列全是 NaN。导出报告的 `pose_trajectory.head_frame` 里多了 `head_from_W`。
  - 参数随录制写进 `session.json`。导出报告的 `pose_trajectory.head_frame` 给出第一帧俯仰角和 IMU 在 W 里的位置。实时画面用最新的 VIO 俯仰角。
  - 2026-12-04 之前的遥操作录制 `session.json` 里没有 `head_frame`，导出时仍在 W 里，夹爪轴也是旧的 `rotate_to_model`；两种录制不能累加进同一个数据集。
- 夹爪开口按 openpi 换算：开度 = (q − 1.286) / (0 − 1.286)，开口 = 开度 × 0.083 m；没有电机反馈时用 `cmd_pct`（质量报告里 `gripper_measured_ratio` 给出实测占比）。
- 以上参数都在 `capture.json` 的 `teleop` 段，录制时整段写进 `session.json`。

**录制**：每个状态包原样存成 `robot` 记录（不丢不降采样）。导出 / 质量检查时再插值到每个头部画面的时刻：位置线性、旋转 slerp、夹爪按电机反馈时刻线性插值、下发关节取最近一次指令；两次状态之间间隔超过 `max_sample_gap_s`（0.1 s）的帧标为无效（原因“没有机械臂状态”）。发送端时间戳按最小接收延迟对齐到采集机时钟，遥操作程序跑在别的机器上也成立。

**手柄按键**：左手柄 Y 键开始 / 结束录制。请求放在状态包的 `record_request` 里重复约 1 秒，采集系统按 `id` 去重，执行和页面“开始录制 / 停止录制”相同的流程（录制名称用页面上的“录制名称”），然后回包给发送端：

```json
{"v": 1, "ack": 7, "recording": true, "session": "Fold_20261130_120000", "elapsed_s": 0, "error": null}
```

录制期间每秒还会回一次状态包（`ack` 为 null）。被拒绝时 `error` 写明原因：未切到遥操作模式、头部画面或状态流没就绪、正在导出等。页面会提示“手柄已开始录制 …”。录制中直读和状态流都中断超过 2 秒（`auto_stop_after_s`），自动结束并保存，原因写进 `session.json` 的 `stop_reason`。

**接口**：`POST /api/teleop/record {"action": "start"|"stop"|"toggle"}`（与手柄同一套逻辑，没有手柄时也能用命令行触发），`GET /api/teleop/status`（状态流频率、阶段、最近的请求与结果）。`python3 tools/teleop_sim.py --host <采集机> --port 63950` 按同一协议模拟状态流，回车相当于按一次 Y 键，用于不上真机联调。

**导出坐标系**：导出页「坐标系」可选：
- 头部坐标系（默认）：手持以首帧 VIO 跟踪原点为原点，遥操作以安装公式中的物理 IMU 为原点；二者同为 z 上、y 水平朝前，原点差异用外参区分（见上）。
- 机器人基座坐标系：原点在两臂基座中点（W：x 右、y 前、z 上）。遥操作直接用机械臂的指尖位姿；手持 UMI 把每条录制的重力参考系整体平移到 W：通过 `pose_from_imu` 把物理 IMU 放到安装公式的位置，再反算首帧录制原点在 W 的位置（θ 取首帧相机光轴俯仰角，α = 0），轴向不变。`observation.state`、`action`、`observation.head_pose` 的位置都加上这个偏移，旋转不变；偏移写在 manifest 的 `pose_trajectory.robot_base`。这相当于假设操作员头部相对手臂的位置和机器人云台相对两臂基座一样，录制中身体移动不跟踪。只用于重力参考系的录制（桌面坐标系、旧的 IMU 坐标系的录制会被拒绝）。两种坐标系不能累加进同一个数据集。

**导出**：遥操作录制导出时 `observation.state` / `action` 仍是 20 维（指尖位置 3 + 旋转 6D 6 + 夹爪开口 1，头部坐标系；旧录制为 W），并多两列：

- `observation.joints`：14 维实测关节角（deg，左 7 + 右 7）；
- `action.joints`：下一帧下发的关节指令（遥操作没有下发时取实测值）。

其他导出规则：
- `robot_type` 为 `tj_marvin_teleop`；
- 不提供头部位姿（`valid.head_pose` 为 false），也不能选按头部相机投影的“手部高清裁剪”；
- 遥操作和手持 UMI 的录制不能累加进同一个数据集文件夹；
- 遥操作录制不需要、也不能离线重算。

需要 `TJ_teleoperation_pico` 配合的改动：独立线程按 100 Hz 发上述状态包（只读状态，不影响 30 Hz 控制循环），左手 Y 键发 `record_request` 并按回包振动手柄（开始短振 1 次、结束短振 2 次、拒绝或 1 秒无回包长振 1 次），退出前若在录制先发结束请求。

## 累加导出到统一数据集

"质量与导出"页面把采集质量、各维度有效率放在最上方；下方是统一的“录制记录 · 导出到 LeRobot”区块，用可滚动列表（不是下拉框）展示全部已停止的录制，点击一行会在上方加载该录制的质量报告，行首复选框决定是否加入本次导出——支持一次勾选多条录制。选好目标后，从“导出到文件夹”下拉框里选一个已有数据集文件夹，或选“+ 新建文件夹…”并填写文件夹名（只能含字母、数字、下划线、短横线），新建文件夹时在“格式”里选 LeRobot v3.0（默认）或 v2.1，选已有文件夹时格式固定为它创建时的格式（服务端也会拒绝按另一种格式追加）。点“导出选中记录”会把勾选的每条录制依次追加进 `outputs/lerobot_datasets/<文件夹名>/`——同一个文件夹名可以反复导出，累积成一个越来越大的数据集，不会覆盖旧数据；同一条录制对同一个数据集文件夹只能累加一次，重复选会被服务端拒绝（避免同一批数据被算两遍）。批量导出中途若某一条失败，之前已成功的部分不会回滚，错误信息会说明已经成功导出了几条。

底层按 LeRobot v3 的 `chunk-XXX/file-YYY` 惯例组织：`data/`、`videos/<camera>/` 各自按累计文件大小是否超过 `data_files_size_in_mb`/`video_files_size_in_mb`（默认 100MB/500MB，取自 `meta/info.json`，首次导出时写入，之后跟着数据集走）决定要不要滚动到下一个 `chunk` 目录；`meta/episodes/` 保持一张持续增长的表，行数超过 `chunks_size`（默认 1000）才会分文件。`meta/tasks.parquet`、`meta/stats.json`（均值/方差用 Welford 并行合并算法精确累加，不需要重新读原始帧）、`meta/manifest.json` 的 `source_datasets` 列表都会在每次追加时更新。跨会话的 `episode_index`/`index`（全局帧号）按已有数据集的累计值做偏移，不会跟新录制的本地编号冲突。

**v2.1 格式**按 LeRobot v2.1（lerobot 0.3.x 及更早的 v2.1 读取器）的布局：每个 episode 一个 `data/chunk-XXX/episode_NNNNNN.parquet`，每路相机一个 `videos/chunk-XXX/observation.images.<名称>/episode_NNNNNN.mp4`（每个 chunk 1000 个 episode，`timestamp` 和视频都从 episode 开头的 0 算起）；`meta/info.json`（`codebase_version: v2.1`，`data_path`/`video_path` 模板、`total_videos`、`total_chunks`）、`meta/episodes.jsonl`（每行一个 episode：`episode_index`、`tasks`、`length`，加上和 v3.0 相同的来源与标注字段，`subtask_spans` 在这里是列表而不是 JSON 文本）、`meta/tasks.jsonl`、`meta/episodes_stats.jsonl`（每个 episode 各列的 min/max/mean/std/count，图像按 LeRobot 的约定是 0–1 范围、形状 (3,1,1) 的每通道统计）；`meta/stats.json` 是全部 episode 的合并统计，给只读 stats.json 的旧读取器用。数据列与 v3.0 完全相同。用 lerobot 0.3.3 的 `LeRobotDataset` 实测能直接加载：逐帧任务文本、视频解码、`delta_timestamps` 取动作块都正常。

v3.0 导出的每个录制对应 `data/`/`videos/<camera>/` 各一个新文件（不是按大小切分单次录制内部），这跟同一生态里另一个独立工具 `~/Workspace/Datasets/tools/merge_lerobot_v3_datasets.py`（把多个独立导出的单会话数据集合并到一起）的实际落盘方式一致——不同的是那个工具的 chunk 阈值字段从来没被真正用来触发过滚动（哪怕单个 chunk 目录实测撑到了 9GB+ 也没分过 chunk），这里是真的按阈值滚动的。

**明确不做的部分**：不生成 `meta/segments.parquet`/`meta/semantic_review.parquet`（多级语义子任务标注）和 `review/*.jpg` 缩略图——这套机制在参考数据集里由一个仓库外部的标注/审核工具产出，这个仓库里找不到对应实现，跟这里的标注模型（每段一句任务文本，或一串子任务、每帧一个子任务提示词）也不匹配，没有必要照搬。

### 数据集文件夹管理

“数据管理”页的“数据集文件夹管理”（原在“处理与导出”页导出区块下方）：列出 `outputs/lerobot_datasets/` 下已有的文件夹（片段数、帧数、录制条数、占用空间），点“查看”展开该文件夹里各条录制贡献的片段/帧数，可以对某一条录制点“删除此录制”，或直接对整个文件夹点“删除文件夹”；两者都会弹窗二次确认，确认后立即生效、不可撤销。

删除整个文件夹就是删掉这个目录，没有特殊逻辑。删除文件夹里的某一条录制更复杂：每次“导出选中记录”都会为这条录制单独生成一份 `data/chunk-XXX/file-YYY.parquet` 和每路相机各一份 mp4（不与其它录制共用），所以这些文件直接整个删掉；但 `meta/episodes/` 是多条录制共用的一张表，而且每一帧的全局 `episode_index`/`index`（帧号）在写入时已经按“此前累计了多少条录制”算成绝对值烧进了 parquet 内容里。因此删除某条录制时，除了从 `meta/episodes/` 里摘掉它的行、删掉它独占的文件之外，还会把**排在它之后**的每条录制在 `meta/episodes/` 和它们各自 `data.parquet` 里的 `episode_index`/`index`（以及 `meta/episodes/` 里记录的视频起止时间戳）统一减去被删记录的片段数/帧数，原地重写这些 parquet 列——不需要重新读原始 SQLite、不需要重新编码视频。`meta/stats.json` 会用剩余全部 `data.parquet` 里的 `observation.state`/`action`/`timestamp` 列重新算一遍（而不是从 Welford 合并结果里反推），避免数值误差累积。`meta/tasks.parquet` 里可能残留不再被引用的任务条目，不影响正确性，不做清理。

v2.1 的文件名就是 episode 编号，所以删除某条录制时除了删掉它自己的 episode 文件，还要把排在后面的每个 episode 按编号从小到大挪到新编号（可能跨到前一个 `chunk-XXX`，视频直接改名，parquet 改写 `episode_index`/`index` 两列），`episodes.jsonl`、`episodes_stats.jsonl` 跟着改编号，`stats.json` 由剩下的 episode 统计重新合并，`info.json` 的总数、`total_videos`、`total_chunks` 一起更新。删完的结果与只导出剩下那些录制得到的数据集逐字节相同。`meta/tasks.jsonl` 同样可能残留不再被引用的任务。

### LeRobot 数据集回放

“数据管理”页最下方的“LeRobot 数据集回放”只读地打开一个 LeRobot 数据集（v3.0，或按 episode 分文件的 v2.x）：在“数据集”下拉框里选 `outputs/lerobot_datasets/` 下的文件夹（“数据集文件夹管理”每行的“回放”按钮也直接打开它），或选“其他路径…”填服务器上的绝对路径，也可以点“浏览…”在弹窗里逐级选择（服务端目录浏览，只读，只列文件夹；LeRobot 数据集文件夹标出版本和 episode 数，双击直接打开）。容器把宿主机的 `/home` 只读挂载到同一路径（`LEROBOT_BROWSE_DIR` 可改），所以宿主机路径直接可用；可浏览范围是这个目录和采集输出目录。浏览器播不了的视频编码（如 v2.x 数据集常见的 MPEG-4 Part 2）由服务端逐帧解码显示。左侧是 episode 列表（时长、任务、子任务、来源录制，可筛选），右侧和“回放与标注”页一样：各路视频同步播放、双臂 3D 轨迹（状态是本系统 20 维双臂格式时）、逐帧 / 上一个与下一个 episode / 倍速 / 播完接着放下一个、进度条，下方是 episode 信息、夹爪开合与高度曲线和当前帧的状态 / 动作数值。空格播放暂停，← → 逐帧。接口：`GET /api/lerobot?path=`（概要与 episode 列表）、`GET /api/lerobot/episode?path=&index=`（逐帧状态与各路视频所在文件和起止时间）、`GET /api/lerobot/video?path=&file=`（mp4，只允许数据集目录内的文件）。

### 导出进度

点“导出选中记录”后，按钮下方显示进度条：第几条 / 共几条、正在导出的录制和总进度（按已渲染的视频帧数计，每 0.4 秒刷新，`GET /api/export/progress`）。全部导出成功后弹窗提示本次新增的 episode 数和数据集累计情况，可直接跳到“数据管理”查看该数据集。同一时间只能有一个导出。

### LeRobot 数据集文件夹

回放面板的“数据集文件夹”可以添加其他文件夹（“+ 添加文件夹…”用同一个服务端目录浏览弹窗选择）。添加后服务端在该文件夹里向下找 4 层，凡是带 `meta/info.json` 的文件夹都算一个 LeRobot 数据集（数据集自己的子目录不再往下找），按文件夹分组列进“数据集”下拉框。列表记在 `outputs/aruco-capture/_lerobot_folders.json`，每次打开页面重新扫描，所以文件夹里新增的数据集会自动出现；点文件夹标签上的 × 只是不再列出，不删除任何文件。路径必须是采集服务看得到的路径（容器里是只读挂载的 `/home`，见 `LEROBOT_BROWSE_DIR`）。接口：`GET / POST / DELETE /api/lerobot/folders`。

## 数据管理与 NAS 上传

左侧栏的“数据管理”页（“回放与标注 / 处理与导出 / 数据管理”三页顶部都有标题、说明和“采集 → 标注 → 导出 → 管理”流程条，可点击跳转）：

- **NAS 连接**：`账号 @ 地址 端口`、rsync 目标目录，以及目标目录下的三个子目录：原始数据 `RawData`、v3.0 数据集 `LerobotV3`、v2.1 数据集 `LerobotV2.1`（默认值按公司 NAS 的 `/mnt/nas/share-all/DMManipulationData`，账号默认 `hzDataCollect`，地址默认 `192.168.0.2`，IP 输入框下拉可选 `192.168.0.2`、`192.168.0.3`，也可手动输入其他地址）。填写内容随填随存：账号、地址、目录都填了就在停下约 1 秒后自动保存到 `outputs/aruco-capture/_nas.json`，没填完的先记在浏览器里，下次打开自动带出。登录用这台电脑自己的 ssh 密钥，不保存密码：第一次使用先在这台电脑上执行一次 `ssh-copy-id -p <端口> <账号>@<地址>`。容器把宿主机的 `~/.ssh` 只读挂载到 `/host-ssh`（`ARUCO_SSH_DIR` 可改），ssh 以 `-F /dev/null`、`BatchMode=yes` 运行，主机密钥第一次连接时记下（`_nas_known_hosts`），之后变了就拒绝连接，确认 NAS 重装过后点“重新信任主机密钥”。镜像里需要 `openssh-client` 和 `rsync`。
- **左栏：本机原始数据 / LeRobot 数据集**（标签切换，记住上次的选择）。原始数据每行是一条录制（开始时间、时长、采样频率、相机路数、采集方式、片段数、导出去向、大小），点一行在下方展开详细参数、有效帧比例和文件清单；LeRobot 数据集每行是 `outputs/lerobot_datasets/` 下的一个数据集（格式、episode 数、帧数、来源录制数、大小），点一行在下方展开它包含的各条录制（可以移除某条录制的导出数据）。每行可以重命名、删除（数据集还能回放），也可以勾选后批量删除。重命名录制时，已导出过的数据集里仍记旧名。正在录制、导出、离线重算、跑模型任务或上传中的不能重命名。
- **右栏：NAS 文件**：浏览目标目录（只能在目标目录之内），新建文件夹、重命名、移动、删除，文件夹大小点“计算大小”才算。删除是永久的：弹窗列出要删除的内容，必须输入 `账号@地址` 才能确认，服务端也会核对。切换左栏标签时右栏自动打开对应的子目录（`RawData` / `LerobotV3`）。
- **中间的箭头**：**→ 上传**把左栏勾选的录制或数据集用 `rsync -a --partial` 传到右栏当前打开的文件夹（同名文件夹只补传变化的文件，不删 NAS 上多出来的）；**← 下载**把右栏勾选的文件夹下载到本机：原始数据标签下作为录制下载到录制目录（必须带 `session.json`），LeRobot 标签下作为数据集下载到 `lerobot_datasets/`（必须带 `meta/info.json`）。下载先写进隐藏的 `.<名称>.part`，完成后才改成正式名称，中断后再下载会续传；本机已有同名的会拒绝。上传和下载共用一条进度条（总进度、当前条目、速度，可取消），箭头上也显示百分比。同一时间只能有一个传输。
- **左栏第三个标签“其他位置”**：工具行的“＋ 添加文件夹”选本机任一目录，按真实目录结构列出其中的 LeRobot 数据集（添加的文件夹 → 子文件夹 → 数据集，可逐层展开 / 折叠），支持和“LeRobot 数据集”标签同样的操作：勾选、展开看来源录制、回放（整个数据集或某条录制）、重命名、删除、从数据集移除某条录制（仅本系统导出的、带 `meta/manifest.json` 的数据集）、→ 上传到 NAS。服务端只允许操作添加过的文件夹之内、带 `meta/info.json` 的数据集，不能改动添加的文件夹本身；“移除文件夹”只是不再列出。为此 compose 把宿主机的 `/home`（`LEROBOT_BROWSE_DIR`）改为可写挂载；容器以 root 运行，从数据集移除录制后，服务会把这个数据集里改写过的文件归还给数据集文件夹原来的所有者，普通账号可以照常修改。接口：`GET /api/lerobot/external?path=`、`POST /api/lerobot/external/rename`、`POST /api/lerobot/external/delete`、`POST /api/lerobot/external/remove-session`。
- “勾选 NAS 上没有的”按三个默认子目录里已有的同名文件夹判断，已有的标“NAS 上已有”。
- **LeRobot 数据集回放**在本页最下方。

接口：`GET /api/rawdata`、`GET /api/rawdata/{name}`、`POST /api/sessions/{name}/rename`、`POST /api/datasets/{name}/rename`；`GET / POST /api/nas/settings`、`POST /api/nas/test`、`POST /api/nas/trust`、`GET /api/nas/list?path=`、`GET /api/nas/size?path=`、`POST /api/nas/mkdir`、`POST /api/nas/move`、`POST /api/nas/delete`（`confirm` 须为账号）、`GET /api/nas/present`、`GET / POST / DELETE /api/nas/upload`（`folder` 为目标文件夹）、`POST /api/nas/download`。

**视频时间戳（v3.0）**：每个 episode 的 `videos/<相机>/from_timestamp`、`to_timestamp` 是它在**自己那个视频文件里**的起止时间。2026-12-02 之前的导出把它写成了跨文件累计的时间（每次导出写的是从 0 开始的新文件，时间戳却接着数据集之前的帧数往后数），除了第一次导出，之后的 episode 都指向视频文件之外，播放器读不出画面，LeRobot 加载器也会读错。现已修正；`dataset.rebase_video_timestamps(数据集目录)` 修复已有数据集（只改 `meta/episodes/`），往已有数据集追加导出或删除录制时会自动先修复一次；回放页遇到没修复的数据集也会自动换算。

**文件归属**：服务在容器里以 root 运行（被动监听机械臂控制器要 `CAP_NET_RAW`，相机和串口也靠 root 访问），但写到 `outputs/` 的东西（录制、标注、导出的数据集、回放预览缓存）每 5 秒会被交还给宿主机用户——以挂载进来的 `capture.json` 的所有者为准，也可以用环境变量 `ARUCO_FILE_OWNER=uid:gid` 指定——所以普通账号可以直接修改、删除，不需要 sudo。“其他位置”里改写过的数据集同样交还给该数据集文件夹的所有者。

**时间**：录制名里的时间戳一律按北京时间（UTC+8）生成，与机器时区无关（RDK 板子上的 `edge_agent.py` 也一样）；页面上显示的时间都按北京时间格式化；容器设了 `TZ=Asia/Shanghai`。

## Cube Marker 布局

每只手臂的定位 cube 贴 **5 个** ArUco 标记（字典 `DICT_4X4_50`），左手 ID 用 `1-5`，右手 ID 用 `7-11`，配置在 `config/devices/x86-aruco/capture.json` 的 `cube_marker_relative_localization.targets[].markers` 里（`gripper_left`/`gripper_right` 各一份）。四个面的几何延续了主 Dashboard `insight3_a`/`insight3_b` 的既有标定（详见 `docs/UMI_CUBE_MARKER_LOCALIZATION.md`），顶面额外多贴了一枚 ID，两个 ID 对应同一物理面：

| 面 | 左手 ID | 右手 ID | Cube 坐标 |
| --- | --- | --- | --- |
| 顶面（主） | 2 | 8 | `Y = -35 mm` |
| 顶面（副，同一面另一枚标记） | 1 | 7 | `Y = -35 mm` |
| 后面 | 3 | 9 | `Z = -35 mm` |
| 左面 | 4 | 10 | `X = -35 mm` |
| 右面 | 5 | 11 | `X = +35 mm` |

顶面贴两枚不同 ID 的标记（1/2、7/8）是因为头部相机俯视时最常看到的就是这一面，多一枚标记提高遮挡/角度变化下的识别覆盖率；其余三面（后/左/右）各一枚。跟主 Dashboard 一样，每个 `corners_cube_m` 必须严格按 OpenCV ArUco 返回的 `top-left, top-right, bottom-right, bottom-left` 顺序填写，顺序错了 `solvePnP` 不会报错但位姿会解错。

## 代码位置

`insight_capture/aruco_capture/` 中：`pose.py` 定位与角点精化，`pose_track.py` 轨迹来源/离线重算/平滑，`export_views.py` 导出图像与裁剪，`segment_settings.py` 静止分段参数，`sources.py` 输入，`v4l2_reader.py` USB 相机读取子进程，`capture.py` 录制，`teleop.py` 遥操作状态流接收与插值，`marvin.py` 旁路直读 Marvin 控制器（关节、夹爪、指尖正解），`dataset.py` 对齐/QC/导出，`action_table.py` 动作表，`preannotate.py` 预标注任务（推理服务在 `insight_capture/vlm_service/`），`devices.py` 扫描稳定设备路径，`app.py` 提供接口，`index.html` / `workbench.css` / `workbench.js` 提供工作台，`trajectory.js` 封装三维绘制，`devices.js` 提供端口扫描和选择。复用现有 cube 几何、VIO 插值、视频写入及 LeRobot 元数据工具，不复制原 Dashboard。

`nas.py` NAS 连接、文件管理与 rsync 上传，`rawdata.py` 本机录制列表与详情，`datamanager.js` 数据管理页。另有（RDK X5 采集板与双目，合并自 lsm/StereoCapture）：`profiles.py` 分离式的板子配置叠加，`edge.py` / `edge_agent.py` / `edge_ctl.py` / `ros_side.py` 采集板模式，`stereo_pose.py` 红外双目定位，`table_marker.py` 桌面坐标系，`subtask_table.py` 快速子任务表，`encoder_line.py` 编码器串口行读取。

## 界面设计参考

本次界面设计采用 [Anthropic frontend-design](https://github.com/anthropics/skills/tree/main/skills/frontend-design) 的设计流程，并按 [Vercel Web Interface Guidelines](https://vercel.com/design/guidelines) 检查键盘操作、标签、焦点、空状态、未保存修改保护和响应式布局。技能用于开发参考，不作为运行时依赖。
