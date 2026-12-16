# 相机组合自动识别与切换

Jetson 自动发现设备，连续两轮识别到唯一一套完整组合后才准备切换。每套需要一个头部设备和两个腕部设备。开始录制、录制中、保存、合包及回放期间等待，空闲时再次核对设备并应用配置。相同组合、相同地址重插时沿用当前配置，视频节点由采集服务重新打开。

| 组合 | 设备身份 |
| --- | --- |
| Insight9 + 双 Insight3 | `insight9_a`、`insight3_a`（右）、`insight3_b`（左） |
| EgoHalo + 双 Insight3 | EgoHalo 采集服务声明的型号，以及同样两个 Insight3 namespace |
| EgoHalo + 双 Insight1 | Insight1 固件型号接口，以及 `insight1_a`（右）、`insight1_b`（左）。两腕都报告 ROS 域 0 时使用同域模板。 |
| EgoHalo + 双单目 UVC | EgoHalo 加自动识别的两台 UQ2168，或已绑定的两台 UVC |

切换到双 UVC 配置后，EgoHalo 前置双目继续在线建图，已登记鱼眼标定的两只腕分别匹配这张地图。时钟和图像预检仍适用。

## 双 Insight 1

在两台 Insight 1 的相机设置中选择 Fast DDS 和 ROS 域 `0`，按右 `insight1_a`、左 `insight1_b` 设置命名空间。EgoHalo 同样使用域 `0`。三个 USB 链路使用不同网段。模板的相机地址为 EgoHalo `169.254.10.1`、右腕 `169.254.20.1`、左腕 `169.254.30.1`。可按现场配置修改 `distributed_recording` 的 `ego_url` 和 `clock_devices`，自动发现成功后也会更新这些地址。

`./scripts/select_device.sh jetson-nx-egohalo-insight1` 可手动选择。预览包括 EgoHalo 四路和每只腕的第一路红外图像。录制配置包含每腕两路原始 JPEG、相机参数、IMU 和设备 VIO。录制前仍须通过时钟和图像预检。

Qt 和手机均可在 EgoHalo 四路总览与单只腕的画面之间切换。左右腕定位使用各自第一路红外 JPEG、原厂鱼眼 CameraInfo、静态 TF 和同曝光 `vio_image`。匹配到 EgoHalo 公共地图后发布 `/insight_global/insight1_a/pose` 和 `/insight_global/insight1_b/pose`。各腕的 `/status` 可查看等待标定、等待位姿或地图匹配状态。位姿参考点为左右目光学中心的中点。

旧域 20 配置沿用图像话题发现。两腕命名空间重复或报告的 ROS 域不一致时，系统等待。

### 换入出厂配置的双腕

1. 确认录制、保存、合包和回放空闲。若相机地址相同，逐台接入或将维护请求绑定到已核实的 USB 接口。先核对固件型号和两腕实际佩戴位置，再分配互不冲突的地址。两台设备的 USB 描述符、MAC 和出厂命名空间可能完全相同。
2. 分别回读设备的 `/api/ip-config`、`/api/camera-config`、`/api/ros-domain-id` 和 `/api/dds-type`。接着检查 `/api/recording/status?camera_topics=1` 里的实际发布话题。若两腕仍共用 `/camera/camera/`，重启前先核对采集程序读取的文件。
3. 部分 Insight1 的管理页保存到 `/app/insight_full_params.yaml`，但 `rv1126b_node` 使用产品配置和 `/userdata/rv1126b/config/user_params.json`。仅对已核实采用该配置的版本，在备份后合并用户字段 `camera_namespace`，右腕为 `insight1_a`，左腕为 `insight1_b`。保留其他字段、出厂配置和标定，在持有采集配置锁并复核空闲后重载对应腕的采集服务。回退时恢复原用户文件，原先无此文件则撤销新增字段。
4. 验收两腕各自的 `infra1`、`infra2`、`imu`、`vio_image` 和 `vio_status`。检查六路预览、实际图像时间戳和时钟预检。更换实体后要重新确认公共地图与两腕的直接匹配，旧会话的静止保持不能代替新观测。

## 手动指定 UVC 左右

普通 UVC 或需要固定左右时，在 Jetson 安装目录运行以下命令。先只插左腕，用第一条命令记下其 `port`，然后插上右腕。按实际输出替换示例端口。

```bash
python3 -m insight_capture.runtime.camera_profiles uvc-devices
python3 -m insight_capture.runtime.camera_profiles bind-uvc --left 1-2.1 --right 1-2.2
```

绑定保存在 `config/uvc-bindings.json`。有唯一 USB 序列号的相机可换口插回。无唯一序列号的相机需插回原 USB 口。视频节点号改变时，原左右预览和录制话题仍会恢复。拔掉一只腕部时，另一只继续采集。拔插期间缺失的帧无法补回，正在录制的 Take 仍按现有断流规则处理。

## 双 UVC 在线地图匹配

在 Jetson 安装目录的 `config/uvc-localization.json` 为每台实体相机登记鱼眼标定。`product` 和 `serial` 或 `port` 可从 `uvc-devices` 查询。优先使用唯一序列号。序列号为空或重复时按物理端口登记，换相机或交换 USB 口时要更新这两项对应关系。标定文件放在 `config/` 下，使用与实际采集分辨率一致的 `mono.calibration.json`。修改后重插对应相机即可加载。

```json
[
  {"product": "1bcf:28c4", "port": "1-2.3", "calibration": "uvc-calibrations/wrist-1.json", "rotation_deg": 0},
  {"product": "1bcf:28c4", "port": "1-2.4", "calibration": "uvc-calibrations/wrist-2.json", "rotation_deg": 180}
]
```

`rotation_deg` 按安装方向填写 `0` 或 `180`，缺省为 `0`。头部地图就绪后，每腕最多每秒查询四帧。几何验证通过时，`/insight_global/uvc_left/pose` 和 `/insight_global/uvc_right/pose` 分别发布对应曝光时刻的光学位姿。各自的 `/status` 和 `/api/mapping` 可查看匹配结果。缺少标定、掉线或看不到已建图的场景时，该腕等待下一次有效匹配，预览和原始录制仍可使用。

安装或升级启用主机上的 `insight-capture-camera-profiles.service`。可用 `python3 -m insight_capture.runtime.camera_profiles scan` 查当前匹配结果，用 `cat config/.device` 查已启用的配置。

开发机用源代码部署时，可在安装目录运行 `bash deploy/install_camera_profiles.sh --user`，由有 Docker 权限的部署用户运行开机服务。

## EgoHalo 与双 UQ2168

同时接入 EgoHalo 和两台 UQ2168（`1bcf:28c4`）时可自动选中 `jetson-nx-egohalo-uvc`。有效的手动绑定优先。手机和 Qt 默认显示 EgoHalo 四路总览，可单独打开各腕部画面。

自动模式将在线 UQ2168 分配给「腕部 1」「腕部 2」。空闲时可插到任意 USB 口，空出的通道会接入新识别的设备，仍在线的一路保持原编号。录制准备、录制和保存期间，每路保持原 USB 连接。掉线的通道会留空，重新枚举的设备等当前 Take 保存结束后才接入。录制话题沿用 `uvc_left` 和 `uvc_right`，腕部编号不代表解剖左右。

UQ2168 原生采集器协商 `1920×1200 MJPEG @ 90 fps`。按常规方式在手机或 Qt 进入任务、启停录制。EgoHalo 保存头部原件，Jetson 保存两腕，采集结束后在录制库按共同编号回传并合包。打开合成的 Take 可生成四路头部加两路腕部的同步回放。

每只腕的 `/uvc_{left,right}/camera/` 下有以下数据。

- `image_raw/compressed` 为相机原始 JPEG。图像 Header 时间由 V4L2 单调时钟换算为 UTC。手机在空闲时调整 Jetson 系统时间后，图像 Header 和帧时序会一起更新 UTC 偏移。
- `frame_timing` 依次保存 V4L2 帧序号、驱动单调时刻、收到图像时的 Jetson 单调时刻、图像 Header UTC，时间单位均为纳秒。
- `imu_raw` 前两个小端 `uint64` 是 USB 请求开始、结束的 Jetson 单调纳秒，后接 128 字节原始 IMU 响应。设备采样时刻和 USB 请求时刻要分别解释。
- `uvc_metadata` 沿用同一封装，两个数依次为缓冲序号和读取时刻，后接驱动送出的原始载荷。

合包要求两腕均有图像、时序和 IMU 数据，原始两端文件随 Take 保留。先用三设备同时工作的一条 60 秒诊断 Take 核对六路画面，再录实际任务长度，检查每腕的实收帧率、帧序号缺口、IMU 连续性和共同有效区间。曝光同步精度需单独测量。

如需复核，在 Jetson 空闲时用该条合包 Take 和左右相机各自的鱼眼标定做离线定位。后两个参数是左右的图像安装旋转，可省略，默认都是 0°。

```bash
./scripts/localize_egohalo_uq2168.sh /path/to/Take /path/to/new-report.json \
  /path/to/left/mono.calibration.json /path/to/right/mono.calibration.json 0 180
```

脚本在私有建图进程中用 Take 中的 EgoHalo 前置双目、CameraInfo、静态 TF 和同曝光 VIO 建图。两腕只查询这张地图。报告给出每腕有效定位数、几何内点、重投影误差及通过验证的光学坐标位姿。返回 0 表示采集审计通过、两腕均有有效定位且至少一组定位相距不超过 50 ms。返回 2 时可从报告查看头部地图、左右腕和时序的各自结果。
