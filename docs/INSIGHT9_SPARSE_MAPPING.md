# Insight9 / EgoHalo 与 Insight3 共享地图定位

当前 Insight9 三相机配置运行 LooperVIO 的持续地标、共视局部 BA、位姿图与几何定位核心。头部和两个腕部各自使用设备 VIO；SuperPoint / SuperGlue 提供视觉特征。原 LooperVIO 工作树只读，迁入来源和适配记录见 [ORIGIN.json](../native_mapping/third_party/loopervio/ORIGIN.json)。

`jetson-nx-egohalo` 使用同一核心和适配器。设备 profile 的 `mapping` 指定头部双目图像、CameraInfo、VIO、IMU 与双目中心的物理坐标系及输出坐标系；Insight9 直接输入红外校正图，EgoHalo 经原有跨域中继和鱼眼校正后输入前置双目图。两种设备只在输入和外参配置上不同，地图优化、匹配和三路同步共用实现。

EgoHalo 使用 CameraInfo 中带标定版本的校正坐标系查 TF；物理双目中心由 `center_left_frame` 和 `center_right_frame` 计算。TF 未到齐时等待；旧标定坐标系的迟到图像不参与当前几何。原始 CameraInfo/TF 不改写、不交换。切换设备仍需启用对应的中继和校正服务，且新算法的实机精度必须用对应硬件数据测量。

## 处理与坐标

1. 头部校正双目按源时间配对，以 CameraInfo 的 P、R 和设备 TF 构造几何，右目匹配经过亚像素和往返检查。
2. 关键帧按时间采样，目标 2 Hz，静止时也持续建立地图。地标保留特征身份，由共视观测进行局部 BA。
3. 主定位使用至少三个关键帧观测且通过多帧重投影检查的地标。头部持续关联共享地图中的可见点并优化当前位姿。
4. 腕部通过检索、匹配、RANSAC 和鲁棒位姿优化定位。地图就绪、腕部初始求解、精修及地图更新共用至少 10 个有效地标的设置。重投影、图像覆盖和几何退化检查继续生效。头部回环的 40 点要求保持独立。头部和 Insight1 使用同曝光的 `vio_image`，Insight3 使用 `vio_image_cov`。高频 VIO 仅监测时钟与输入连续性。
5. 回环验证实际相机位置与旋转的一致性，更新位姿图后融合通过重投影检查的地标。腕部观测仅在滤波器接受后写入 C++ 缓存；地图点融合后追踪替换身份，使用更新后的三维点重算同一图像位姿。拒绝观测不覆盖已经接受的约束。头部与两腕作为同一地图版本一次提交，再生成展示点云。

对每台设备，`C = T_map_imu @ inverse(T_odom_imu)`，发布位姿为 `C @ T_odom_imu @ T_imu_center`。三台设备分别维护自己的 VIO 坐标，不作为刚性相机架处理。公共世界坐标系为 `insight9_map`，输出的是双目中心，目标 30 Hz。

三路在共同的 30 Hz 时间网格上插值，Pose 与 TF 的时间戳相同；各设备依据自身可用的定位与 VIO 独立发布。启动时使用初始 100 个高频 VIO 样本的接收差最小值，将设备时间映射到 ROS 时间，并冻结 `source_clock_offset_ns`，避免后续传输抖动移动时间轴。Insight9 可能发布设备启动计时，不能将其直接当作 UTC；否则所有图像都会被误判为重置前的旧帧。`clock_method` 明确报告 `initial_receive_delay_minimum`，录制前 NTP 校验仍独立保留；该映射不代表硬件曝光同步。

同曝光位姿的平移增量与前一段运动、IMU 加速度范围比较。超过已有 5 cm 修正边界与加速度允许位移之和时，估计为 SDK 平移修订，在连续运动坐标中吸收该偏移；不限制正常移动速度，不新增 IMU 缺口或停止发布门槛。该判断是运动模型估计，不是外部真值；状态 `odometry` 保留修订次数。原始图像、IMU 和 SDK VIO 录制不改写。

可靠重定位更新后验后也经过现有平滑输出，不直接替换发布坐标。沿用 50 ms 时间常数与 0.15 m/s 修正注入速度；旋转修正按相机间距离计入杠杆效应。平滑存在过渡时间，轨迹连续不等于定位误差为零。

头部 RGB 光心与双目中心不同。若用 RGB 图像测板，评估必须通过其独立 TF 外参换算；使用红外图像测板时也应换算到所发布的双目中心。相机间相对平移偏差与公共板中心一致性偏差是不同指标，应分别标注。

## 服务与手机

- `insight9-sparse-mapper`：单一 C++ 地图所有者，串行执行地图写入、BA、回环和视觉查询。
- `insight3-global-localizer`：三路 ROS 输入适配、VIO 时间插值、位姿与状态发布。
- `superglue-inference`：既有 SuperPoint / SuperGlue 推理服务。

适配器直接订阅相机的校正图像；Dashboard 不再向旧 `/insight_mapping/...` 话题重复中继腕部图像。

EgoHalo 完整录制保留远端原始 `/egohalo/camera/` 数据，同时在 Jetson 保存校正双目图、CameraInfo、校正状态、两腕双目输入与 VIO 状态、地图诊断和三路全局位姿。分端过滤只排除远端原始相机前缀，不排除 Jetson 生成的 `/egohalo/rectified/` 观测。

三路位姿和状态保留原有话题：`/insight9_sparse_map/{pose,status}`、`/insight_global/insight3_a/{pose,status}`、`/insight_global/insight3_b/{pose,status}`。保留地标描述子云及标定参考图/点话题。状态含算法名、定位支持、会话 ID、重置时间和最后建图源时间，便于完整录制后离线复核。

手机使用 `/mobile`，继续通过 `/api/mobile/start`、`/api/mobile/stop` 录制，通过 `/api/mapping/reset` 开启新建图会话。只调用 `/insight_global/reset` 一次，等待服务完成再返回；清除三路定位与旧观测。录制可以先于校准开始，原始图像、VIO、CameraInfo、TF、地图位姿和状态一并保存。

## 现场判断

手机和 Qt 使用 `GET /api/mapping` 中各路的 `localization_stage`。头部沿用 `statuses.insight9`，腕部键名取自当前设备配置。旧版的 `localized`、`tracking_mode` 和 `reason` 继续保留。

| 现象 | 依据与处理 |
| --- | --- |
| 头部在建图 | 比较原始地标数 `raw_landmarks`、至少三帧共视数 `multiview_landmarks` 和通过优化的 `map_point_count`。后者达到 `required_landmarks` 才开始腕部搜索。持续缺少共视时，保持有纹理物体在画面中，缓慢平移。 |
| 头部更新慢 | `map_update_hz` 是最近 10 秒内实际写入的关键帧频率，随停顿下降。另查图像、同曝光位姿和推理状态。30 Hz 位姿输出与 2 Hz 头部采样均不代表实际建图频率。 |
| 双腕未匹配 | `reference_attempts` 记录本次实际尝试的参考数，`best_support` 是其中最多的有效地图对应数。查看 `match_failure` 区分查询特征少、参考帧支持不足、共同特征不足、几何验证失败。可让腕部观察头部已经建过图的区域。 |
| 腕部仍输出坐标 | `static_hold` 表示静止保持已有修正，`reacquiring` 表示等待运动后的新匹配，`vio_only` 表示运动推算。只有头部可用、会话和地图代次与版本相符、腕部近期确认匹配时才显示 `map_matched`。 |
| 输入重连或丢失 | `transport_renewals` 计数的是 ROS 输入重建，物理断连另查内核日志。重连清空旧图像队列。VIO 超过两秒无新数据即取消已定位显示。源时间连续时保留地图，时间偏移跳变时重新收集时钟样本。 |
| 地图消失 | 查 `generation`、`last_reset_reason` 和各路 `tracking_epoch`。头部 SDK 重启、源时钟倒退、使用中的头部几何变化或显式重建会清空公共地图。腕部单独重启只使该腕旧定位失效。 |

验收时分别记录三机校时和图像预检、有效点增长、双腕当前匹配、输入重连后代次及首个有效位姿。录制预检允许通过时，腕部仍可能在搜索。需要精度结论时另做独立几何测量。

腕部底部遮罩只读取 `config/runtime.json` 中的 `localization.gripper_mask_height_ratio`，取值为 `[0, 1)`；缺少配置或值无效时直接报错。设置页保存后从下一次腕部特征处理生效，状态中的同名字段记录实际应用的比例。各设备 profile 使用相同的配置结构。

## 构建和验证

构建命令、依赖和真实核心的几何检查见 [native_mapping/README.md](../native_mapping/README.md)。只重建并切换两项定位服务，摄像头接收和采集 Dashboard 独立运行。

同包对照使用相同图像、原始 VIO、内外参和特征，从空地图按录制接收顺序重建，调用各版本实际的位姿发布逻辑。新版在统一采样时刻使用当时已有的三路修正，再按记录的时钟偏移换回图像源时间进行评估。独立板观测只用于误差计算，不作为地图约束，不进行误差驱动的裁切、尺度拟合或位姿对齐。

对照比较两版共同有效观测的相对位置 RMSE 和旋转误差；各版完整有效观测及定位覆盖另存。回放的核心几何结果与实际推理耗时、ROS 发布频率、录制完整性分别检查。保存源文件、执行文件、输入清单和逐点结果的指纹，以便复算。

EgoHalo 完整录制使用设备 H.264 输出；MJPEG 输出不会进入 H.264 建图输入。静态外参订阅保留 100 条启动样本，接收各独立发布器的锁存外参后，由现有录制起点重发逻辑写入同一个包，避免只保存部分设备或漏掉校正坐标系。
