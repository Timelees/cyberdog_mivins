# mivins_core 接口详解

`mivins_core` 是 CyberDog 视觉惯性里程计（MIVINS）的核心算法库，由 CMake 按顺序编译四个子模块：

```
mivins_frontend  →  vins_backend  →  mivins_interface  →  mivins_api
```

整体数据流如下：

```mermaid
flowchart TB
    subgraph API["mivins_api (C 风格对外 API)"]
        MiVins_StartUp
        MiVins_ImgInput
        MiVins_ImuInput
        MiVins_OdomInput
    end

    subgraph Interface["mivins_interface (编排层)"]
        SvoInterface
        DataAlign
        LooseCouple
        PoseUpdate
    end

    subgraph Frontend["mivins_frontend (前端 VO)"]
        ChannelFrameBase
        ChannelImu
        ChannelOdom
    end

    subgraph Backend["vins_backend (后端优化)"]
        VinsBackendInterface
        Estimator
    end

    MiVins_ImgInput --> SvoInterface
    MiVins_ImuInput --> SvoInterface
    MiVins_OdomInput --> SvoInterface
    SvoInterface --> ChannelFrameBase
    SvoInterface --> DataAlign
    SvoInterface --> LooseCouple
    SvoInterface --> PoseUpdate
    ChannelFrameBase --> VinsBackendInterface
    ChannelFrameBase --> ChannelImu
    ChannelFrameBase --> ChannelOdom
    VinsBackendInterface --> Estimator
```

---

## 1. mivins_api — 对外 C 风格 API

**文件**：`mivins_api/mivins_api.h`、`mivins_api.cpp`

这是 ROS 节点（如 `mivins_ros2`）与算法库之间的**最外层封装**，内部持有一个全局 `SvoInterface` 单例。

| 接口 | 功能 |
|------|------|
| `MiVins_StartUp(config, calib)` | 初始化系统，加载配置与标定，创建完整 pipeline |
| `MiVins_ImgInput(ts, images, depths)` | 输入图像（及可选深度图） |
| `MiVins_ImuInput(ts, acc, gyr)` | 输入 IMU 加速度/角速度 |
| `MiVins_OdomInput(ts, orientation, position, vel, gyr)` | 输入机器人里程计（四足底盘 odom） |
| `MiVins_StatusInput(motion_id)` | 输入运动状态（站立/行走/跳跃等） |
| `MiVins_GetStage()` | 获取当前 VO 阶段（初始化/跟踪/丢失等） |
| `MiVins_GetPipelineType()` | 获取 pipeline 类型（Mono/Stereo/TripleWithDepth） |
| `MiVins_GetImuStatus()` / `MiVins_GetOdomStatus()` | 检查 IMU/Odom handler 是否有效 |
| `MiVins_GetLastFramesPose(sensor_type)` | 获取最新帧位姿（imu/camera 等） |
| `MiVins_GetLastFramesCamPose()` / `MiVins_GetLastFramesIMUPose()` | 获取相机/IMU 位姿 |
| `MiVins_GetAlignedOdom()` / `MiVins_GetLatestAlignedOdom()` | 获取与图像时间对齐的 odom 位姿 |
| `MiVins_GetCameraImuCalib()` / `MiVins_GetImuBaselinkCalib()` | 获取外参标定 |
| `MiVins_SetStableMode()` | 开启稳定模式（用于特定场景初始化） |
| `MiVins_SaveFile()` / `MiVins_finish_SaveFile()` | 保存轨迹/日志 |
| `MiVins_ShutDown()` | 关闭并重置系统 |

---

## 2. SvoInterface — 核心编排层

**文件**：`mivins_interface/include/svo/svo_interface.h`、`mivins_interface/src/svo_interface.cpp`

这是算法库的**中枢**，负责组装各子模块、调度数据流、融合 VIO 与 odom。

### 2.1 支持的 Pipeline 类型

```cpp
enum class PipelineType {
    kRgbd,              // RGB-D（当前未启用）
    kMono,              // 单目
    kStereo,            // 双目
    kTripleWithStereo,  // 三目+双目（当前未启用）
    kTripleWithDepth    // 三目+深度（CyberDog 主要使用）
};
```

### 2.2 运动状态枚举

```cpp
enum MotionMode {
    POWER_ON = 0,
    LYING = 101,
    STANDING = 111,
    WALKING = 303,
    JUMPING = 126,
    UpStair = 340,
    DownStair = 341,
    Climbing = 342
};
```

### 2.3 核心成员模块

| 成员 | 类型 | 作用 |
|------|------|------|
| `svo_` | `ChannelFrameBase` | 前端 VO pipeline |
| `imu_handler_` | `ChannelImu` | IMU 数据缓存与预积分 |
| `odom_handler_` | `ChannelOdom` | 里程计数据缓存 |
| `header_tracker_` | `HeadTracker` | 3DoF EKF 姿态预测（IMU 重力对齐） |
| `vins_backend_interface_` | `VinsBackendInterface` | VINS 后端滑窗优化 |
| `data_align_` | `DataAlign` | 图像/IMU/Odom 时间对齐 |
| `loose_couple_` | `LooseCouple` | VIO 与 odom 松耦合融合 |
| `pose_updater_` | `PoseUpdate` | VIO 与 odom 位姿对齐/校正 |

### 2.4 主要方法

| 方法 | 功能 |
|------|------|
| `processImageData()` | 处理图像：设置 IMU 先验 → 前端跟踪 → 松耦合/位姿更新 |
| `inputImuData()` | 写入 IMU，同时喂给 `ChannelImu`、`DataAlign`、`HeadTracker` |
| `inputOdomData()` | 写入 odom，供后端约束与松耦合使用 |
| `setImuPrior()` / `setImuPrior_3dof()` | 为当前帧设置 IMU 旋转/姿态先验 |
| `setOrientationPrior()` | 设置方向先验 |
| `looseCoupleProcess()` | VIO 异常时，用 odom 补偿位姿 |
| `updatePose()` | 用 `PoseUpdate` 校正 VIO 与 odom 的坐标系偏差 |
| `abnormalProcess()` | VIO 异常检测与处理 |
| `getStage()` / `getTrackingQuality()` | 查询跟踪状态与质量 |
| `getAlignedOdom()` / `getLatestAlignedOdom()` | 获取时间对齐后的 odom 位姿 |
| `processOdom()` | 对 odom 数据进行预处理 |
| `SvoShutdown()` | 重置所有子模块状态 |

---

## 3. Factory 工厂接口

### 3.1 svo_factory.h

**文件**：`mivins_interface/include/svo/svo_factory.h`

按配置创建前端与辅助模块：

| 工厂方法 | 创建对象 |
|----------|----------|
| `getImuHandler()` | `ChannelImu` |
| `getOdomHandler()` | `ChannelOdom` |
| `getLooseCoupleHandler()` | `LooseCouple` |
| `getPoseUpdateHandler()` | `PoseUpdate` |
| `makeMono()` | 单目前端 `ChannelFrameMono` |
| `makeStereo()` | 双目前端 `ChannelFrameStereo` |
| `makeTripleWithDepth()` | 三目+深度 `ChannelFrameRgbdFisheye` |

### 3.2 vins_backend_factory.h

**文件**：`mivins_interface/include/svo/vins_backend_factory.h`

| 工厂方法 | 创建对象 |
|----------|----------|
| `makeBackend()` | `VinsBackendInterface`（按相机数量与配置） |

---

## 4. mivins_frontend — 前端视觉里程计

基于 **SVO（Semi-Direct Visual Odometry）** 半直接法，负责帧间跟踪、特征管理、关键帧选择。

### 4.1 ChannelFrameBase — 前端基类

**文件**：`mivins_frontend/mivins_base/include/mivins/channel_frame_base.h`

所有 VO pipeline 的抽象基类，维护状态机与地图。

**核心接口**：

| 方法 | 功能 |
|------|------|
| `AddImageBundle()` | 输入多相机图像（+ 深度） |
| `AddFrameBundle()` | 输入已构建的帧束 |
| `SetRotationPrior()` / `SetPositionPrior()` | 设置 IMU/运动先验 |
| `stage()` | 当前阶段：`kPaused` / `kInitializing` / `kTracking` / `kRelocalization` 等 |
| `trackingQuality()` | 跟踪质量：`kInsufficient` / `kBad` / `kGood` |
| `NeedNewKf()` | 关键帧选择策略 |
| `GetLastFrames()` | 最新处理帧束 |
| `IsBackendValid()` | 后端是否已挂载 |
| `SetVinsBackend()` | 挂载 VINS 后端 |
| `Start()` / `Reset()` | 启动/重置状态机 |

**内部子模块**（组合而非继承）：

| 子模块 | 功能 |
|--------|------|
| `SparseImgAlignBase` | 稀疏光度对齐（帧间位姿估计） |
| `Reprojector` | 地图点重投影匹配 |
| `PoseOptimizer` | 位姿图优化 |
| `DepthOptimization` | 深度/逆深度滤波 |
| `Initializer` | 初始化（单目/双目/RGBD） |
| `FeatureTracker` | 特征跟踪 |

### 4.2 具体 Pipeline 实现

| 类 | 文件 | 传感器配置 | 特点 |
|----|------|-----------|------|
| `ChannelFrameMono` | `channel_frame_mono.h` | 单目 | 单目 SVO，尺度需 IMU/后端初始化 |
| `ChannelFrameStereo` | `channel_frame_stereo.h` | 双目 | 立体三角化得深度，含 `StereoTriangulation` |
| `ChannelFrameRgbdFisheye` | `channel_frame_rgbdfisheye.h` | 三目+深度 | CyberDog 主 pipeline，鱼眼+深度，支持 VINS 初始化 |
| `ChannelFrameArray` | `channel_frame_array.h` | 多相机阵列 | 多相机扩展 |

### 4.3 ChannelImu — IMU 通道

**文件**：`mivins_frontend/mivins_base/include/mivins/channel_imu.h`

| 功能 | 说明 |
|------|------|
| `AddMeasurement()` | 缓存 IMU 原始数据 |
| `GetMeasurements()` | 按时间窗口取 IMU（供预积分） |
| `PreintegratedImuMeasurement` | IMU 预积分（ΔR、Δv、Δp） |
| `GetAccelerometerBias()` / `SetGyroscopeBias()` | 偏置读写 |
| 静止检测 | `IMUTemporalStatus`（kStationary/kMoving/kUnkown） |

### 4.4 ChannelOdom — 里程计通道

**文件**：`mivins_frontend/mivins_base/include/mivins/channel_odom.h`

| 功能 | 说明 |
|------|------|
| `AddOdomMeasurement()` | 缓存原始 odom |
| `AddOdomMeasurementProcessed()` | 缓存处理后 odom |
| `GetMeasurements()` | 按图像时间戳取 odom |
| `GetCorresPose()` / `GetLatestPose()` | 查询对应/最新 odom 位姿 |
| `OdomCalibration` | baselink ↔ odom 外参标定 |

### 4.5 HeadTracker — 3DoF 姿态预测

**文件**：`mivins_frontend/mivins_ekf_3dof/include/mivins/ekf_3dof/head_tracker.h`

基于 EKF 的 IMU 姿态估计，用于：

- 图像处理前提供旋转先验
- 重力方向对齐（`setImuPrior_3dof`）
- 高频姿态插值

| 方法 | 功能 |
|------|------|
| `OnAccelerometerData()` / `OnGyroscopeData()` | 接收 IMU 数据 |
| `GetPose()` | 获取指定时刻的预测位姿 |
| `Resume()` / `Pause()` | 启动/暂停跟踪 |

### 4.6 其他前端子模块

| 模块 | 路径 | 功能 |
|------|------|------|
| `FeatureTracker` | `mivins_tracker/` | 特征点检测与跟踪 |
| `FeatureDetector` | `mivins_direct/` | 直接法特征检测 |
| `SparseImgAlign` | `mivins_img_align/` | 稀疏图像对齐 |
| `CameraModels` | `mivins_camera_models/` | 针孔/鱼眼/全向相机模型 |
| `FastCorner` | `mivins_fast_corner/` | FAST 角点检测（含 NEON 加速） |
| `Utils` | `mivins_utils/` | 数学、CV、性能监控工具 |

---

## 5. vins_backend — VINS 滑窗优化后端

### 5.1 BundleAdjustment — 后端抽象接口

**文件**：`mivins_frontend/mivins_base/include/mivins/bundle_adjustment.h`

定义前端与后端之间的**统一契约**：

| 虚函数 | 功能 |
|--------|------|
| `tryToInitialize()` | 尝试 VINS 初始化（SFM + IMU 对齐） |
| `addFrameBundle()` | 将关键帧加入滑窗并触发优化 |
| `inputImu()` / `inputOdom()` | 注入 IMU/Odom 约束 |
| `getMotionPrior()` | 为前端提供运动先验 |
| `updateLatestStates()` | 优化后回写最新状态 |
| `getMargedKF()` | 获取被边缘化的关键帧 |
| `isBackendOK()` | 后端是否正常工作 |
| `getOdomVelScale()` / `getOdomGyrScale()` | odom 速度/角速度尺度 |
| `getWindowsSize()` | 滑窗大小 |
| `getFrameBundle()` / `getRefFrames()` | 获取帧束/参考帧 |

### 5.2 VinsBackendInterface — 具体实现

**文件**：`vins_backend/include/vins_backend_interface.h`

继承 `BundleAdjustment`，是前端与 Ceres 优化器之间的桥梁。

**核心流程**：

1. **初始化**：`tryToInitialize()` → SFM + IMU 重力对齐 + 尺度恢复
2. **每帧处理**：`addFrameBundle()` → 运动检测 → IMU/Odom 预积分 → 非线性优化
3. **运动先验**：`getMotionPriorWithImu()` / `getMotionPriorWithOdom()`
4. **异常处理**：`motionDetect()` + `VinsOutlierRejection`

**内部方法**：

| 方法 | 功能 |
|------|------|
| `predictWithImu()` / `predictWithImuRK4()` | IMU 运动预测 |
| `predictWithOdom()` | Odom 运动预测 |
| `alignImuAndOdom()` | IMU 与 Odom 数据对齐 |
| `processImu()` | IMU 数据处理 |
| `motionCheck()` / `motionDetect()` | 运动状态检测 |
| `updateLandmarks()` | 更新地图点 |

### 5.3 Estimator — Ceres 优化核心

**文件**：`vins_backend/include/estimator/estimator.h`

| 组件 | 功能 |
|------|------|
| `FrameManager` | 滑窗帧管理 |
| `Initializer` | 视觉-惯性初始化 |
| `MotionDetector` | 运动状态检测 |
| `optimize()` | Ceres 构建代价函数并求解 |
| `marginalization()` | 老帧边缘化 |

### 5.4 优化因子

**路径**：`vins_backend/include/factor/`

| 因子 | 约束类型 |
|------|----------|
| `ImuFactor` | IMU 预积分 |
| `OdomFactor` | 里程计位姿/速度 |
| `OdomFactorS1d` / `OdomFactorS3d` | 1D/3D odom 约束变体 |
| `VisualBaseFactor` | 视觉重投影 |
| `DiffBundleDiffCamFactor` | 跨帧跨相机视觉约束 |
| `DiffBundleSameCamFactor` | 跨帧同相机视觉约束 |
| `SameBundleDiffCamFactor` | 同帧跨相机视觉约束 |
| `MarginalizationFactor` | 滑窗边缘化 |
| `PoseLocalParameterization` | 位姿局部参数化 |
| `IntegrationBase` / `IntegrationOdom` | 预积分基类 |

### 5.5 初始化模块

**路径**：`vins_backend/include/initial/`

| 模块 | 功能 |
|------|------|
| `Initializer` | 视觉-惯性联合初始化 |
| `InitialAlignment` | 重力方向与尺度对齐 |
| `InitialExRotation` | 外参旋转估计 |
| `InitialSFM` | 结构-from-运动 |
| `Solve5Pts` | 五点法求解 |

---

## 6. 融合与辅助模块（mivins_interface）

### 6.1 DataAlign — 多传感器时间对齐

**文件**：`mivins_interface/include/svo/data_align.h`

| 方法 | 功能 |
|------|------|
| `inputImu()` / `inputOdom()` | 接收传感器数据 |
| `align(img_ts)` | 以图像时间戳为基准对齐 IMU/Odom |
| `getAlignedOdom()` | 返回插值后的 odom 4×4 位姿 |
| `getLatestAlignedOdom()` | 返回最新对齐 odom |
| `getImuMeasurements()` | 获取指定时间段的 IMU 数据 |
| `imuInterpolation()` / `odomInterpolation()` | 线性/SLERP 插值 |
| `inputRecalOdom()` / `recalculateOdom()` | odom 重计算（处理跳变） |

### 6.2 Interpolation — 位姿插值工具

**文件**：`mivins_interface/include/svo/interpolation.h`

| 方法 | 功能 |
|------|------|
| `poseInterpolation()` | 四元数 SLERP + 位置线性插值 |
| `linearInterpolation()` | 速度线性插值 |
| `R2ypr()` / `ypr2R()` | 旋转矩阵与欧拉角转换 |
| `quatSlerp()` | 四元数球面线性插值 |

### 6.3 LooseCouple — VIO/Odom 松耦合融合

**文件**：`mivins_interface/include/svo/loose_couple.h`

VIO 跟踪异常时的**降级策略**：

| 方法 | 功能 |
|------|------|
| `addFrameBundle()` | 输入 VIO 位姿与关键帧标志 |
| `getFusedPose()` | 输出融合位姿（VIO + odom 增量） |
| `getFusedPose(img_ts)` | 指定时刻的融合位姿 |
| `isAbnormal()` | 检测 VIO 是否异常 |
| `abnormalDetection()` | 异常检测逻辑（偏航跳变、距离比等） |
| `abnormalProcess()` | 异常时用 odom 增量补偿 |
| `initWithOdom()` | 是否用 odom 初始化全局坐标系 |
| `getOdomData()` | 获取指定时刻 odom 数据 |
| `reset()` | 重置融合状态 |

**异常检测参数**（`LooseCoupleOptions`）：

| 参数 | 含义 |
|------|------|
| `kf_vio_size` | 缓存的关键帧 VIO 数量 |
| `init_time_thresh` | 初始化时间阈值 |
| `ab_continuous_cnt` | 连续异常帧计数阈值 |
| `ab_backtrack_ts` | 异常回溯时间 |
| `ab_delta_yaw` | 偏航变化阈值（度） |
| `ab_dist_ratio` | 距离比阈值 |
| `ab_direct_angle` | 方向角阈值（度） |
| `use_imu_rot` | 是否使用 IMU 旋转 |

### 6.4 PoseUpdate — VIO/Odom 坐标系对齐

**文件**：`mivins_interface/include/svo/pose_update.h`

解决 VIO 与 odom 坐标系不一致的问题，分三阶段：

```cpp
enum class PoseUpdateStage {
    kStart,        // 收集数据
    kInitializing, // 估计 VIO→Odom 变换
    kAdjusting     // 在线微调 + Z 轴补偿
};
```

| 方法 | 功能 |
|------|------|
| `updatePose(Twb_i, Twb_o, is_kf)` | 输入 VIO 位姿与 odom 位姿，输出校正后位姿 |
| `getStage()` | 获取当前阶段 |
| `getRot()` / `getTrl()` | 获取估计的旋转/平移变换 |
| `getCompZ()` | Z 轴漂移补偿量 |
| `getTransformation()` | 获取完整变换 |
| `getLastTarPose()` | 获取最新目标位姿 |

**配置参数**（`PoseUpdateOptions`）：

| 参数 | 含义 |
|------|------|
| `ini_pose_num` | 初始化所需位姿数量 |
| `adj_pose_num` | 调整阶段位姿数量 |
| `opt_pose_num` | 优化位姿数量 |
| `adjust_pose` | 是否启用位姿调整 |
| `compensate_z` | 是否补偿 Z 轴漂移 |
| `moving_th` / `initia_th` | 运动/初始化阈值 |

---

## 7. 典型数据处理流程

以 CyberDog 三目+深度 pipeline 为例：

```
1. MiVins_StartUp(config, calib)
   ├─ 创建 ChannelFrameRgbdFisheye（三目+深度前端）
   ├─ 创建 ChannelImu / ChannelOdom（若配置启用）
   ├─ 创建 LooseCouple / PoseUpdate（若配置启用）
   └─ 创建 VinsBackendInterface（若 backend_opt 启用）

2. MiVins_ImuInput(ts, acc, gyr)
   → ChannelImu 缓存
   → DataAlign 对齐队列
   → HeadTracker EKF 更新

3. MiVins_OdomInput(ts, orientation, position, vel, gyr)
   → ChannelOdom 缓存
   → DataAlign 对齐队列

4. MiVins_ImgInput(ts, images, depths)
   ├─ setImuPrior()           → HeadTracker 提供旋转先验
   ├─ svo_->AddImageBundle()  → 前端 SVO 跟踪
   │   ├─ SparseImgAlign      → 帧间位姿估计
   │   ├─ Reprojector         → 地图点匹配
   │   ├─ PoseOptimizer       → 局部位姿优化
   │   └─ VinsBackend         → 滑窗 BA（若启用 backend_opt）
   ├─ looseCoupleProcess()    → VIO 异常时用 odom 补偿
   └─ updatePose()            → PoseUpdate 坐标系对齐

5. MiVins_GetLastFramesPose("imu")
   → 输出最终融合位姿
```

---

## 8. 模块依赖关系总结

| 层级 | 模块 | 职责 |
|------|------|------|
| **API** | `mivins_api` | C 风格对外接口，供 ROS/应用层调用 |
| **编排** | `SvoInterface` | 组装 pipeline、调度数据、融合策略 |
| **工厂** | `svo_factory` / `vins_backend_factory` | 按配置创建各组件 |
| **前端** | `ChannelFrameBase` 及子类 | 半直接 VO：跟踪、建图、关键帧 |
| **传感器** | `ChannelImu` / `ChannelOdom` | IMU/Odom 缓存、预积分、时间查询 |
| **姿态** | `HeadTracker` | 3DoF EKF 高频姿态预测 |
| **后端** | `VinsBackendInterface` / `Estimator` | 滑窗 BA、IMU/Odom/视觉联合优化 |
| **融合** | `DataAlign` / `LooseCouple` / `PoseUpdate` | 时间对齐、异常降级、坐标系校正 |
| **工具** | `Interpolation` / `mivins_utils` | 插值、数学与 CV 工具 |

---

## 9. 目录结构

```
mivins_core/
├── CMakeLists.txt              # 顶层构建，串联四个子模块
├── mivins_api/                 # 对外 C API
│   ├── mivins_api.h
│   └── mivins_api.cpp
├── mivins_interface/           # 编排层与融合模块
│   ├── include/svo/
│   │   ├── svo_interface.h     # 核心编排类
│   │   ├── svo_factory.h       # 前端工厂
│   │   ├── vins_backend_factory.h
│   │   ├── data_align.h        # 时间对齐
│   │   ├── loose_couple.h      # 松耦合融合
│   │   ├── pose_update.h       # 位姿校正
│   │   └── interpolation.h     # 插值工具
│   └── src/
│       └── svo_interface.cpp
├── mivins_frontend/            # SVO 前端
│   ├── mivins_base/            # 核心 VO pipeline
│   ├── mivins_tracker/         # 特征跟踪
│   ├── mivins_direct/          # 直接法
│   ├── mivins_img_align/       # 图像对齐
│   ├── mivins_camera_models/   # 相机模型
│   ├── mivins_ekf_3dof/        # 3DoF EKF
│   ├── mivins_fast_corner/     # 角点检测
│   └── mivins_utils/           # 工具库
└── vins_backend/               # VINS 后端
    ├── include/
    │   ├── vins_backend_interface.h
    │   ├── estimator/          # 估计器
    │   ├── factor/             # 优化因子
    │   ├── initial/            # 初始化
    │   └── common/             # 公共定义
    └── src/
```

---

## 10. 关键配置项（config YAML）

在 `SvoInterface` 构造函数中读取的主要配置项：

| 配置键 | 类型 | 说明 |
|--------|------|------|
| `pipeline` | int | Pipeline 类型（1=Mono, 2=Stereo, 4=TripleWithDepth） |
| `use_imu` | bool | 是否启用 IMU |
| `use_odom` | bool | 是否启用 Odom |
| `use_loose_couple` | bool | 是否启用松耦合融合 |
| `use_pose_update` | bool | 是否启用位姿校正 |
| `backend_opt` | bool | 是否启用 VINS 后端优化 |
| `use_imu_only_for_gravityalign_` | bool | IMU 仅用于重力对齐 |
| `use_constraint_odom` | bool | 是否用 odom 作为约束 |
| `use_processed_odom` | bool | 是否使用处理后 odom |
| `set_initial_attitude_from_gravity` | bool | 从重力初始化姿态 |
| `automatic_reinitialization` | bool | 自动重新初始化 |
| `exposure_time_enable` | bool | 是否启用曝光时间补偿 |
