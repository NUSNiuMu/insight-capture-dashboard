# 部署与升级

系统只维护 Qt 桌面、手机页面和共用后端。Qt 在 Jetson 宿主机运行；Docker 运行相机适配、录制、建图定位和处理服务，不运行桌面浏览器。

## 当前设备与入口

```bash
./scripts/select_device.sh jetson-nx-egohalo  # 切换配置并同步服务
./scripts/run_dashboard.sh                   # 后端启动后返回
./native_dashboard/run.sh                    # Qt 桌面
```

`jetson-nx` 使用 Insight9 + 双 Insight3，`jetson-nx-egohalo` 使用 EgoHalo + 双 Insight3。设备差异位于 `config/devices/<name>/`，代码共用 `main`。

手动切换前先检查配置和写入权限，随后停服并替换 `cameras.json`、`runtime.json`。采集组启动失败或后端健康检查失败时恢复旧配置并尝试重启原服务。单独的定位组启动失败只告警，保留已经生效的相机组合。跨 ROS 域启用转发，校正配置启用校正，编码输入启用 H.264 编码。无需手动指定 Compose profile。切换前结束录制和保存，切换后重新校准。

正式采集配置默认使用 ROS Domain 0。升级时会将旧的 Domain 20 默认配置迁移到 0，并保留相机角色、标定和录制设置。USB 发现会读取相机实际发布的域，仍在其他域的旧相机可由 Jetson 转发到采集域。

连接采集热点后，手机访问 `http://10.77.0.1`，无需输入端口或路径。其他网络默认访问 `http://<Jetson-IP>:8765/mobile`。自定义端口时，在部署目录的 `.env` 设置 `DASHBOARD_PORT`，重新运行安装或升级以同步宿主机服务，Qt 也可用 `--server` 指定完整地址。任务和两端合包在手机底部管理区或 Qt 中完成。退出 Qt、关闭手机页面或结束启动脚本，不停止 Docker 后端。

## 定位暂不可用时

在部署目录执行 `docker compose ps`。Dashboard 与配置选中的相机服务先启动，随后启动推理、建图和定位。首次构建 TensorRT 引擎时，手机和 Qt 仍可使用。原始录制继续检查相机、设备 VIO、校时、话题和存储。明确要求全局位姿的任务仍检查实际位姿和定位状态。

推理预热期间无需重启。引擎恢复后，定位服务会在后续有效帧重试。若定位组启动报错，可先查看 `docker compose logs --tail 80 superglue-inference insight9-sparse-mapper insight3-global-localizer`。排除问题后，在录制和保存结束后运行 `./deploy/device_services.sh start`。服务名沿用原版，适用于 EgoHalo 和 Insight 1 组合。

若录制中出现实时监测中断，请正常结束并保存当前条目，随后复核原始文件。后端会等写入和保存结束再请求重启。此时直接重启容器可能中断写入。

## 开发机准备

在 Orin NX / JetPack 6 的宿主机准备 Docker、NVIDIA 容器运行时和 Jetson Multimedia API 头文件。当前 Qt 与原生硬解为 aarch64 Jetson 实现，不承诺普通 PC 或其他 Jetson 型号直接兼容。

```bash
./native_dashboard/build.sh --prepare-builder
./native_dashboard/build.sh
./scripts/select_device.sh jetson-nx-egohalo --no-start
node web_dashboard/build.js
./deploy/setup_host.sh --device jetson-nx-egohalo
```

准备构建镜像和模型需要网络。已有依赖、Qt 程序及模型的客户机运行不需要公网，仍需相机局域网和本机后端。在全新目录使用 `--no-start` 可以离线准备配置。已有配置的 Compose 项目会检查录制状态，确认空闲后才写入，不自动启停服务。

## 生成发布包

在已验证并提交的主线工作目录构建：

```bash
./deploy/build_release.sh "$RELEASE_VERSION" "$ARM64_OFFLINE_DEBS" "$RTL8822CE_DRIVERS"
```

离线软件包目录须有 APT 的 `Packages` 或 `Packages.gz` 索引。驱动目录按 `<内核版本>/rtl8822ce.ko` 组织。唯一的正式安装包是 `release/insight-jetson-<版本>.run`，包含三套 ARM64 运行镜像、Qt、宿主机依赖、驱动和更新器。包内记录版本和源码提交，安装时核对包内文件与 Dashboard 镜像来源，并在安装目录保留相同的 `RELEASE` 记录。发布方随包提供对应的 SHA-256。Insight9 和 EgoHalo 共用此包。

## 首次安装与升级

升级前结束录制，等保存和合包完成，再关闭 Qt。首次安装填新目录，升级填原目录。两种情况执行同一条命令：

```bash
sudo bash ./insight-jetson-<版本>.run /安装目录
```

安装包离线准备宿主机依赖，加载应用镜像，安装相机发现、自动切换、校时、热点和硬件服务。升级保留现场配置、标定、任务和原始录制，已有热点名称和密码沿用原值。需要重启加载无线驱动时，按包旁的热点结果提示操作，重启后验证结果会自动更新。安装器只有在后端和必要宿主机服务通过检查后才报告完成。

升级末尾会比对镜像和服务状态。若仅有服务仍在预热，安装器会提示并退出，不持锁等待。此时保留旧镜像、安装包和日志所示的旧运行目录，查看 `.upgrade-cleanup.json` 的 `not_ready` 字段和 `docker compose ps` 确认进度。该次跳过的清理不会在后台自动运行。服务缺失或明确不健康时安装器报告失败。

正式安装器在停服前只读预检配置迁移。若提示 JSON 损坏，请按报错路径修复原文件或从已确认的备份恢复，再重试升级。

安装器保留 Ubuntu 的 `docker.io`、`containerd` 和 `runc`，也支持已有的 Docker CE。全新设备从包内安装 Docker CE。缺少 `docker compose` 时会离线补装插件。已有插件若不支持 `config --environment` 或 `config --format`，请更新 Compose 插件后重试，无需卸载 Docker。

源码开发仍使用根目录 Compose 挂载源码。正式部署使用包内 Compose 挂载现场配置和数据。独立热点修复脚本留作维护工具，日常安装和升级使用正式 Jetson 包。

## 存储

在部署目录 `.env` 指定采集盘，例如：

```text
INSIGHT_ROSBAG_HOST_DIR=/media/nvidia/INSIGHT_USB/rosbags
INSIGHT_ROSBAG_REQUIRED_SOURCE=/dev/disk/by-uuid/<采集盘UUID>
```

核对实际挂载和稳定设备标识后启动。宿主机核对 UUID 链接和挂载设备后，将设备号传给容器复核。默认允许使用备用盘，回退原因保留在状态接口的 `storage.fallback_reason`，不产生采集告警。开启 `require_primary_storage` 后主盘不可用仍会阻止录制。`config/`、`rosbags/`、`outputs/`、`runs/` 均为现场数据，不随源码清理删除。

保存位置可以选择采集根目录或普通子目录。任务、录制包和内部暂存目录不可用作下次录制的保存位置。已保存待合包的数据会保留目标名称，重复使用时需更换名称。历史同名数据保留原样。若旧目录内嵌套其他录制，请先备份并核对归属。

## 验证

v2.1.1 固定为后续版本的升级基线，沿用单文件 `.run`、统一配置迁移和升级后清理流程。普通功能更新不重复 v2.0.6、v2.0.7、v2.0.8、v2.1.0 的全量升级矩阵；复用本次兼容性结果，只做构建产物校验、“上一正式版 → 新版”的基本升级检查，以及当次修改功能的针对性验证。

2026-11-04 已实际完成上述四版到 v2.1.1 的直接升级，覆盖 Insight9 和 EgoHalo 配置；配置、标定、任务和原始 MCAP 保留，升级后的 Qt 与手机页面检查通过。

升级器、配置迁移、安装布局、Compose、运行依赖或录制数据格式发生变化时，再针对受影响的旧版本补测，不自动重跑全部历史版本。

- `/healthz`：后端可响应且未检测到 ROS 执行器异常。执行器异常时返回 HTTP 503，停止录制接口仍可用。
- `/api/cameras`：对应相机图像/VIO是否新鲜。
- `/api/mapping`：地图、三路定位与时钟状态。
- `/api/mobile/status`：实际录制、保存和设备列表。
- Qt：六个工作页面及空间视图、回放及手动合包。
- 手机：任务、录制启停、校准、单路预览和合包。

健康状态不代替相机有数据、录制不掉帧或定位精度验收。开发验收记录要区分模拟 UI、真实设备、保存文件和离线测量。

`deploy/systemd/insight-capture.service` 是启动模板，调用与手动入口相同的服务选择逻辑。部署时按实际用户和目录配置该模板；已有 Docker 服务仍保留各自重启策略，不在系统里新增第二套定位进程。
