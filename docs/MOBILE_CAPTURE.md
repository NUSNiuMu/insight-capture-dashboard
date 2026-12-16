# 三相机手机采集

手机与 Jetson 连接同一个 Wi-Fi，在浏览器打开 `http://<Jetson 地址>:8765/mobile`。

EgoHalo 配置默认录制八路 H.264 图像：头部四路直接保存原始码流，两腕各自的 infra1/infra2 由 Jetson 硬编后保存到原话题名加 `/h264`。定位及实时预览继续使用原始腕部图像。建图校正图像和标定参考图不写入录制包；内参、外参、原始 VIO、统一位姿和定位状态仍保存。八路均参与合包时的共同区间与缺帧检查。H.264 是编码格式，不代表各路同时曝光或不会丢帧。

腕部编码服务为 `recording-h264-encoder`，使用 NVENC Baseline、无 B 帧、每路 8 Mbit/s，保留原始图像时间戳和 frame_id。服务在接收图像前预热四个编码器，不以软件编码回退。起录恢复写入后请求四路 IDR，每个 IDR 携带 SPS/PPS；合包仍从各路首个完整可解码 IDR 计算共同区间。停止时先排空已接收帧，再停止 MCAP 写入。输入队列超过 16 帧、时间戳回退或编码错误均明确报错；编码统计写入 `/insight_capture/recording_h264/status`，实际丢帧结论仍以包内时间戳、码流连续性和解码计数为准。起录关键帧与停止排空通过本机 `127.0.0.1:8768` 控制，不依赖跨 DDS 实现的服务调用。
当前现场地址为 `http://192.168.19.222:8765/mobile`；DHCP 地址变化后以 Jetson 实际地址为准。
无需安装 App。页面从当前配置读取设备、头部类型和预览视角，支持 Insight9 或 EgoHalo 与两台 Insight3。

## 完整校准录制

1. 在采集页选择数采任务，确认三台设备的图像、原始 VIO、相机参数、存储和时钟检查通过。
2. 点击“开始录制”，等待“正在录制”。此时不要求已经建图或全局定位成功。
3. 点击“重新校准”，让头部观察环境、两台腕部看到共同区域，在“校准与定位”查看各自进度。
   这会清空当前地图并重新定位，不会重新估计相机内外参。
4. 继续录制静止、运动、离板及回板过程；用于误差评估的标定板全程固定。
5. 点击“结束并保存”，等待“保存完成”或“两端已保存，待回传合包”。EgoHalo 两端保存完成即可继续下一条；采集结束后手动回传合包。

完整过程记录原始输入、校准前后状态和可用的全局位姿。地图状态中的会话编号、`generation`
和 `last_reset_wall_ns` 给出重置边界；离线精度统计从校准完成后开始。标定板只作为离线测量参照，
不向在线算法提供标签布局或尺寸。

普通采集模式允许录制中校准，校准请求尚未返回时也能发出停止命令。起录、停止、保存期间，以及原始 VIO 标定专用录制期间禁止重置。
图像或原始 VIO 不全时也不能校准。定位和原始录制状态独立显示，“VIO 推算”不算当前地图匹配就绪。

## 共用录制与数据

- 手机复用普通录制的预检、任务编号、起停和保存流程，没有独立的手机录制模式或备用录制器。
  手机和桌面操作同一条普通采集；停止请求在录制器持锁时核验路径，旧请求不会停止新的一条。
- 校准前起录仅取消对全局位姿就绪的要求，仍要求原始图像、VIO、相机参数、必要话题和存储正常。
  EgoHalo 仍执行现有双端预检、NTP 及两两时钟偏差门槛，缺失输入和时钟失败均不能起录。
- EgoHalo 使用现有双端协调器：头部原始四路 H.264、VIO、IMU、内参与工厂外参由头部 TF 卡保存；
  Jetson 记录两腕双目、VIO、IMU、三路统一位姿、头部校正输入及建图诊断，然后校验取回并合并。
- 数据写入当前任务目录，完整原始参与者目录和合并包均保留。校准前尚无发布内容的派生话题会在产生后进入同一条录制。
  静态 TF 在正式写入时按 child frame 汇总重发，包含设备和校正视角的外参。
- 页面显示录制目录和剩余空间。没有改变设备配置选择、存储选择或自动重建失败数据的行为。
- 状态接口为 `GET /api/mobile/status`；起停为 `POST /api/mobile/start`、`POST /api/mobile/stop`。
  命令携带唯一 `command_id`，停止还必须携带状态返回的 `output_path`。重复命令不会重复起录。

## 断线与预览

手机断网、锁屏或关闭页面不会停止录制；重新打开后可以查看并停止当前采集。保存期间显示实际双端合并状态，
不会因为停止命令已受理就提前显示“保存完成”。建图接口失败也不会禁用录制停止按钮。

点击“开启预览”后选择配置中的视角；EgoHalo 提供四路头部视角及两路腕部视角。一次只开一路，
复用现有 WebRTC/H.264 通道和信令。浏览器须支持 H.264 WebRTC；视频异常直接提示，不增加图片回退。
切入后台时关闭该页面的视频连接，回到前台时重新建立同一种连接。

## 验证记录（2026-10-29）

- 25 项既有录制/运行时回归及 11 项手机流程检查、7 项适配几何及重置边界检查通过，覆盖 Insight9/EgoHalo 共用录制、
  缺 VIO、缺内参、时钟失败、重复命令、旧停止请求、跨域拒绝、起录/保存保护和录制中重置。停止操作与后台校时共用生命周期锁，串行完成。
- 新地图仅接收重置边界后的曝光帧，空点云使用同一边界时间，避免录制中重置使派生话题时间戳倒退；
  保留原始时间戳和严格合并校验，不以修写消息时间或跳过数据解决。
- 候选服务用真实 EgoHalo 与两台 Insight3，从手机尺寸浏览器依次完成开始录制、录制中校准、
  三路重新定位、关闭重开页面、停止和双端保存。正式部署前回读原始与合并包，核验校准边界和输入完整性。
- 真实验证包保存 43 个话题、38,343 条合并消息和 17 个静态外参帧，记录了校准前后的两代状态及重新定位。
  原始文件与合并计数一致；头部左目有 2 个时间戳间隔估计缺帧，编码参考连续，该质量提示保留并显示，
  不将功能流程通过标记为零丢帧验收。
- 320、390、768 像素宽度检查无横向溢出。页面的设备、任务、六个预览选项和存储提示均按配置显示。
- 现场腕部配置为持续向 Jetson 校时，保留原有 NTP 门槛。没有通过删除时钟检查绕过起录限制。

验证脚本和证据：`~/workspaces/insight_capture_tests/mobile_egohalo_20261029/`。

### 3D trajectory

The phone trajectory view preserves XYZ in the shared localization frame (meters), with Z up. Drag to orbit; pinch to zoom and pan, or select Pan mode for one-finger panning. Arrow keys orbit, Shift+arrows pan, +/- zoom and Home fits the view. Head and wrist traces retain their separate colors and line patterns. Only localized devices are shown.

The orbit/projection convention was copied and adapted from the locally reviewed EgoHalo TrajectoryPanel at d190cd4e7a8bf950284c625c45bbab2c3478dd26. InsightCapture owns this implementation; build, runtime and upgrade require no EgoHalo directory, service or resources.

The phone replaces each received pose snapshot/delta result as a complete array. Its point arrays are treated as immutable display data rather than deeply reactive objects; all three 1500-point traces, updates, coordinate values and orbit controls remain unchanged.
