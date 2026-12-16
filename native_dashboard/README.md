# Jetson 原生 Qt 采集台

Qt Quick Controls 控制界面、Qt Quick 3D 模型/轨迹、GStreamer H.264 硬件解码的独立客户端。复用现有 Dashboard HTTP/WebSocket 服务与 ROS 图像订阅；本机优先使用直接预览通道，远程连接使用 WebRTC。

当前实现统一在 `main`。Qt 是唯一完整桌面端；手机网页保留现场控制。发布包和镜像升级会提供 Qt 可执行文件及运行库。

8 个原生页面的功能与验证范围见 [对齐清单](PARITY.md)。侧边栏按任务、采集、处理与设置分组，默认仍进入采集/空间页。

## 构建与启动

本机验证环境：Jetson Orin NX、JetPack R36.4.3、Ubuntu 22.04、GStreamer 1.20、Qt 6.2.4、X11。

```bash
./native_dashboard/run.sh
```

不带参数时默认连接本机 `http://127.0.0.1:8765`，以 30 FPS 目标全屏启动；缺少可执行文件或运行库时直接提示安装；源码改动后显式执行 `./native_dashboard/build.sh`。Dashboard 后端需保持运行。传入参数时按指定参数启动。

构建需要 Docker、本地 Qt 构建镜像和本机 Jetson Multimedia API 头文件。首次准备或更新构建镜像时，在有外网的环境执行 `./native_dashboard/build.sh --prepare-builder`；也可通过 `docker load` 导入保存的镜像。Qt 在独立 Ubuntu 22.04 构建容器内安装，运行库导出到 `.native-build/runtime`；运行时使用宿主机已有的 NVIDIA/GStreamer 驱动，避免替换 JetPack 多媒体栈。非标准 SDK 目录可通过 `JETSON_MM_HEADERS` 指定。

日常构建容器使用 `--network none --pull=never`，不访问外网、不自动拉取镜像，也不依赖 Docker bridge。联网准备构建镜像时使用 host 网络；无需修改系统防火墙。构建镜像不存在时立即提示准备步骤，不在启动时联网安装依赖。

断外网使用的准备要求和验证范围见 [离线使用](OFFLINE.md)。已准备好的可执行文件和运行库可直接启动，不需要 Docker 构建；如果只有 `qt-runtime.tar` 而运行库未解包，启动脚本会从本地归档恢复它。

`--server` 可以指定后端地址。本机 loopback 地址且后端支持时，Insight3 原始图像、Insight9 JPEG 和 Ego 原始 H.264 都通过 `/ws/native` 预览。Insight9 在 Qt 端使用 Jetson JPEG 硬件解码。远程地址和旧后端使用 WebRTC，端口取相机 API，仍需 ICE 可达。可用 `INSIGHT_NATIVE_TRANSPORT=webrtc ./native_dashboard/run.sh` 作旧链路对照。当前客户端使用 Jetson 专用解码器，尚未适配普通 PC。

`--fps 25` / `--fps 30` 设置预览目标，也可在界面顶部切换。它控制服务端请求目标，不保证最终显示率。

```bash
native_dashboard/run.sh --fps 30 --quit-after 60 --diagnostics /tmp/insight-native.json
```

诊断文件包含连接状态、姿态可见性、模型载入结果、轨迹点数、各路视频累计输出/丢弃计数和输出 FPS。视频计数取自 GstBaseSink，表示输出端接收并渲染的 buffer，不能视为显示器扫描输出次数。3D FPS 是 Qt 场景实际重绘率；静止场景按需绘制。

## 已接入的功能

- 本机直接预览 Insight3 腕部、Insight9 或 Ego 头部。WebRTC 视频通过 `webrtcbin → rtph264depay → h264parse → nvv4l2decoder → nv3dsink` 使用 NVMM 硬件解码结果。
- 实时姿态、三模型、夹爪开合、轨迹显示/保留/清除；支持鼠标旋转、平移、缩放。遵循后端姿态可见性和轨迹 generation/sequence；断线隐藏过期姿态并重连获取快照。
- GLB 模型缓存；为 Qt 6.2 转换 `KHR_mesh_quantization` 和 `EXT_texture_webp`，保持原模型内容。
- 任务进入/结束、录制启停、作废最近一条、采集检查、新建地图。
- 已准备 MP4 回放、暂停/继续、时间轴拖动、视频时间驱动的姿态和轨迹、返回实时。回放使用录制库的稳定 bag ID。
- 录制列表仅在首次打开、手动刷新和停止录制后读取，避免反复扫描录制目录。

## 实现边界

视频采用嵌入 Qt 窗口的原生子窗口。这使当前 JetPack 可以直接使用 NVIDIA sink，但不是共享 QML 纹理：不支持任意 QML 遮罩/旋转和覆盖层。弹出菜单与确认框打开时暂时隐藏视频子窗口，避免遮挡。

轨迹使用 Quick 3D 三角形带状几何，顶点着色器按屏幕宽度展开，头部 6 像素、双手 5 像素，与网页版宽度设置一致；旋转和缩放保持可见宽度。近裁剪面交叉在透视除法前处理，重复点不生成退化线段。姿态坐标使用 ROS → Qt 右手坐标转换，米换算为厘米。

实时 H.264 解码启用 `disable-dpb=true`，避免 Insight3 的解码缓冲积累。仅适用于当前无 B 帧的实时编码流，MP4 回放保留正常 DPB。诊断文件中的 `decode_median_ms` / `decode_p95_ms` 匹配解码器输入和输出的 PTS，统计最近最多 120 帧，不包含相机曝光、网络和屏幕扫描延迟；无有效样本为 -1。排查时可用 `INSIGHT_NATIVE_DECODER_DPB=1` 临时恢复默认 DPB 做对照。[NVIDIA 低延迟模式说明](https://docs.nvidia.com/jetson/archives/r36.4.3/DeveloperGuide/SD/Multimedia/AcceleratedGstreamer.html#supported-decoder-features-with-gstreamer-1-0)。

本地客户端已接入任务、录制库、评分、优化、独立录制和设置页面，随客户发布包交付。长时间运行、断电恢复和现场录制质量仍需后续验收。

## 验证原则

真实视频与只读姿态连接现有设备；录制、任务和地图的自动化操作使用独立模拟后端，不对现场执行录制或地图重置。比较性能时关闭旧浏览器，保留后端和相机，分别采样服务端编码计数与原生输出计数，并排除启动、退出与会话重置区间。

参考：[NVIDIA Accelerated GStreamer](https://docs.nvidia.com/jetson/archives/r36.4.3/DeveloperGuide/SD/Multimedia/AcceleratedGstreamer.html)、[GstVideoOverlay](https://gstreamer.freedesktop.org/documentation/video/gstvideooverlay.html)、[Qt RuntimeLoader](https://doc.qt.io/qt-6/qml-qtquick3d-assetutils-runtimeloader.html)。

## 2026-10-10 本机预览与姿态性能优化

- 本机 Insight3 省掉主机 H.264 编码、WebRTC 与再次解码；Ego 保持设备 H.264 原码流。复用录制订阅，录制先入队，再交给预览；不新增 DDS 图像 reader。
- 任务/录制状态 GET 的目录与磁盘读取移到线程，统计缓存由录制/作废写入立即失效；外部修改最迟约 30 秒刷新。
- 隐藏或未变化的轨迹不重建几何；姿态、模型、夹爪和轨迹分开通知。保留轨迹显示最多 4096 点，超限均匀抽稀并保留起止点；完整录制不受影响。
- 离线设备停止媒体连接和轮询，恢复后自动连接；只更新在线状态，避免每次状态变化销毁全部视频卡片。
- 现场两台 Insight3 90 秒实际输出约 30 FPS；后端本机预览收到帧至显示 sink 入口 P95 8.9/8.3 ms。该指标不含设备、USB/DDS 接收前或屏幕扫描时间。

详细链路、诊断含义和验收边界见 [性能记录](../docs/NATIVE_PERFORMANCE.md)。Ego 重连后实际六路、运动统一定位及长时间录制仍待验收。

## 2026-09-10 模型朝向与空间布局对齐

- 修复模型局部朝向：Babylon 在左手场景加载 GLB 时反射 X 轴，Qt 场景相对网页反射 Z 轴，两者差异需要在配置旋转之后补一个局部 Y 轴 180° 旋转。后端姿态与轨迹坐标转换保持一致。
- 当时采用左侧三路视频、右侧 3D。当前实时视频列按图像比例和可用高度收紧，完整等比例显示并取消左右内边距，把省出的宽度交给 3D。Ego 六路在 2560×1440 全屏下，视频区约 1245 px、3D 约 1274 px；六路水平留白均在 1 px 内。非全屏缩放及三模型加载验证通过；缺少视频尺寸的回放保留原分栏宽度。默认观察方向、目标高度、距离和视场角与网页一致。
- 对照仓库实际 Babylon 运行库，验证三轴姿态、复合模型配置旋转和三个局部方向向量，最大误差 `2.14e-7`。隔离后端验证三模型加载、三路 MP4 实际解码、布局比例、暂停/跳转/继续/返回实时，客户端正常退出。
- 现场只读验证三路真实视频持续输出、三模型加载和各 300 点轨迹，输出端丢弃均为 0；截图检查布局通过。更新后的 Qt 客户端已启动，未操作现场录制或地图。
- 可复核脚本、诊断与截图：`~/workspaces/insight_capture_tests/qt_layout_20260910/`。

## 2026-09-10 轨迹与延迟验证

在同一 Qt 客户端中用默认 DPB / 低延迟两种配置各运行 25 秒。以下为稳定阶段诊断窗口内最近 120 个匹配帧的解码器输入→输出耗时中位数；不是相机到屏幕的总延迟。

| 视频 | 默认 DPB | 实时低延迟 | 低延迟输出端丢弃 |
| --- | --- | --- | --- |
| Insight3 A | 420.5 ms | 5.4 ms | 0 |
| Insight3 B | 423.6 ms | 6.0 ms | 0 |
| Insight9 | 36.7 ms | 16.7 ms | 0 |

- 三路原生视频、模型和轨迹实际显示通过。模拟轨迹实际鼠标旋转/缩放通过，截图验证角色颜色保持不变。
- 几何回归覆盖空轨迹、单点、重复点、三角形端点、有限值、包围盒及清除；切换回放不再产生空顶点缓冲警告。
- 隔离模拟后端的任务、录制按钮状态和标准含 B 帧 MP4 回放通过：暂停、跳到约 5 秒、继续、返回实时，客户端正常退出。未操作现场录制或地图。
- 原始诊断、截图及脚本：`~/workspaces/insight_capture_tests/qt_native_20260910/`。其中早期独立 Python WebRTC 探针崩溃，未用于结论；延迟数据取自随后 Qt 自身的 PTS 配对诊断。短时验证不代替长时现场验收。

## 2026-09-09 验证记录

- 已在真实 Jetson 显示三路视频；原有 Firefox 窗口按用户要求关闭，采集、建图和定位后端保持运行。
- 模拟后端的实际鼠标操作通过：进入任务、开始/停止录制、采集检查、加载已有 MP4、暂停后跳到约 5 秒、继续、返回三路实时。跳转后校验视频位置和暂停状态，客户端正常退出。
- 三模型载入成功，运动轨迹和姿态可见；头盔量化顶点转换后包围盒恢复为有限值。
- 修复了 nv3dsink 窗口句柄设置时机、原生子窗口销毁顺序、NVIDIA transform 会话未初始化导致的退出异常。回放使用每个 IDR 的 H.264 参数集、byte-stream 格式和解码后队列，解决本机暂停跳转阻塞。
- 初版反复扫描录制库时，编码/输出只有约 20–21 FPS；改成按需读取后，25 档基本达到目标，30 档编码约 29.1–29.3 FPS。最终每档预热 8 秒、采样约 20 秒，输出率使用各路自身采样时钟计算：

| 目标 | Insight3 A 输出 | Insight3 B 输出 | Insight9 输出 | 输出端丢弃 | 客户端 CPU |
| --- | --- | --- | --- | --- | --- |
| 25 FPS | 24.72 | 24.41 | 24.51 | 三路均 0 | 53% 单核 |
| 30 FPS | 28.96 | 28.56 | 29.39 | 三路均 0 | 78% 单核 |

CPU 来自客户端进程累计 ticks，不包含后端和 GPU；原始样本归档在本机 `~/workspaces/insight_capture_tests/native_dashboard_20260909/`。

以上是短时、未录制情况下的验证，不等于现场满负载录制或长时运行验收。视频输出计数也不是屏幕扫描次数；没有把不同时间采集的网页数据当作严格 A/B 性能结论。


## 定位状态

视频卡片显示地图匹配、定位确认中、静止约束、VIO 外推、未定位、位姿输入中断或设备离线；Ego 显示建图状态。绿色地图匹配代表当前几何观测与已确认修正一致，VIO 外推表示沿用已有坐标关系，不能据模型可见或后端连接推断定位可靠。黄色静止约束表示后台根据图像和 VIO 的静止证据保持已定位的世界位姿，期间暂停重复地图匹配，不代表正在获得新的地图观测，也不证明首次位置准确。空间视图显示确认地图点数；回放显示录制回放。诊断 JSON 的 `localization` 包含每设备的模式、标签和颜色。

六路建图竞争优化与验证边界见 [性能记录](../docs/NATIVE_PERFORMANCE.md)，候选一致性和相对位置排查见 [Ego 建图说明](../docs/EGOHALO_MAPPING.md)。


## 静止模型抖动（2026-10-12）

实时模型位置与四元数使用轻量自适应低通：低速时抑制高频噪声，运动时提高截止频率；没有额外帧队列或渲染定时器。默认低速截止 3 Hz；超过 2 cm/5° 的瞬时跳变、超过 250 ms 的输入间断、轨迹 generation 变化和重新显示直接采用新位姿。回放直接使用录制时间轴的位姿。

`position` / `rotation` 保留原始输入，模型使用 `displayPosition` / `displayRotation`；建图、统一定位、ROS 发布、录制和轨迹历史不变。诊断 `spatial.position` / `rotation` 表示模型实际显示值，`sourcePosition` / `sourceRotation` 表示未平滑值，位置单位为 Qt 场景厘米。逐帧延迟诊断补充 `display_position_lag_mm`，便于区分输入到达与显示平滑残差。

同一段真实静止位姿离线对照：三模型逐帧位置与旋转变化的 P95 约下降 46–57%；模拟 20 cm/s 平移与 90°/s 转动，最大残差约 2.24 mm / 0.39°。该结果是过滤同一输入的对照，不是光学端到端延迟，也不是定位精度改善。慢速地图修正或真正的漂移仍会显示，不能靠显示平滑保证定位正确。

## 任务操作请求回归

两个“End task”入口都向 `/api/tasks/current/end` 发送 `task_id`。采集页使用当前显示的任务；确认弹窗记住打开时的任务 ID，其他查看端切换任务后由后端拒绝过期操作。Qt 优先显示后端 `message`，兼容原有 `error` 和网络错误。

已有 Qt 6 开发环境可独立构建请求与 QML 回归，不需要相机或 NVIDIA 设备；使用隔离网络和临时目录执行：

```bash
cmake -S native_dashboard/tests -B <scratch>/qt-task-actions -DCMAKE_BUILD_TYPE=Release
cmake --build <scratch>/qt-task-actions -j1
ctest --test-dir <scratch>/qt-task-actions --output-on-failure
```

测试使用虚构任务和回环 HTTP 服务，检查两个结束入口、两个起录入口及停止录制的实际 JSON、弹窗打开后另一端切换任务的身份保留，以及两种 Qt 客户端对 HTTP 409 提示的读取。该测试不替代实体桌面、相机和录制验收。

Qt 两个起录入口向 `/api/recording/start` 发送显示任务的 `task_id`，后端在录制转换锁内、暂停预览和预检之前核对。已变更的任务返回409，不分配Take或打断预览。旧脚本省略该字段时继续使用当前任务；显式提供的字段必须是非空字符串。主题、录制名和 `native_relaxed_preflight` 含义保持。

Spatial、Recorder 和跨页顶栏共用 Dashboard 的录制状态轮询和起停命令。停止请求携带同一份状态里的 `output_path` 和 `recording_mode`，本地或分布式管理器在锁内核对身份。过期请求返回 409，另一条 Take 保持原状态。旧脚本省略两个字段时仍可停止当前录制，显式提供时两项均须为非空字符串。

Spatial 的 **Check** 调用 `GET /api/preflight?require_global_pose=false`，按普通采集要求检查默认输入。未带参数的 `GET /api/preflight` 保持原有全局位姿检查。两种方式均保留时钟、相机输入、话题与存储检查。手动检查的结果不替代实际起录时的预检。

“Reject last take”确认窗口使用本项目原生ActionConfirmation组件，打开时复制任务ID、Take编号及显示名，后续轮询不替换确认目标。实际接受后将身份传入command及后端状态库锁内检查；过期确认返回409。重复相同作废决定保持原决定时间，修改原因可更新；原始数据不删除。重置地图沿用同一原生确认组件的原行为。

Qt“New map”的启用与命令检查共用canResetMapping：普通capture录制中允许在线校准；专用vio_calibration、回放、起录/停止/保存中禁止。其它客户端的operation_in_progress也纳入状态。服务端在共用采集转换锁内核对并发出重置RPC，发出后即释放锁，等待应答不会阻止停止录制；HTTP取消不能让尚未发出的重置绕开转换锁。
