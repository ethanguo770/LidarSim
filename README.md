# LidarSim

[English](#english) | [简体中文](#简体中文)

<a id="english"></a>

## English

`LidarSim` is a self-contained UE 5.5 Runtime plugin containing a CPU line-trace LiDAR Actor. Its runtime module depends only on Unreal Engine's `Core`, `CoreUObject`, and `Engine` modules; it does not require another simulator plugin or a vendor SDK.

## Install and use

1. Copy this directory to `<Project>/Plugins/LidarSim/` and regenerate project files if your IDE requires it.
2. Open the project. The plugin is enabled by default; it can also be checked under **Edit > Plugins > Sensors > LidarSim**.
3. Ensure scanned geometry blocks the configured trace channel (default `Visibility`).

### Recommended: Child Actor Component

The shortest vehicle setup uses UE's built-in `Child Actor Component`; no custom wrapper component is required:

1. Open the vehicle (or any moving Actor) Blueprint and add a **Child Actor** component.
2. Set **Child Actor Class** to `LidarSimActor`, or to a Blueprint subclass containing your preferred LiDAR defaults.
3. Set the Child Actor component's relative location/rotation or socket. The arrow points along LiDAR +X (forward).
4. Configure the LiDAR in **Child Actor Template**. If the editor does not expose the template fields you need, edit them on the Blueprint subclass instead.
5. At runtime use **Get Child Actor -> Cast To LidarSimActor**, bind `On Frame Ready`, and call `Get Latest Frame` or `Get Latest World Points`.

The LiDAR remains an independent `ALidarSimActor`; `Child Actor Component` only owns, attaches, and follows it. Parent translation and rotation are inherited automatically.

You can also place `LidarSimActor` directly in a level and drag it under another Actor in the **World Outliner**, or attach/spawn it from C++:

```cpp
LidarActor->AttachToActor(
    MovingActor,
    FAttachmentTransformRules::KeepRelativeTransform,
    SocketName);
```

The Actor auto-starts by default. It ticks in `PostPhysics` and adds its attached parent as a tick prerequisite. A typical Blueprint flow binds `On Frame Ready`, receives the sensor and sequence number, then calls `Get Latest Frame` only when the full point array is needed. The event intentionally does not copy the point cloud.

## Default configuration

| Setting | Default |
| --- | ---: |
| Channels | 16 |
| Horizontal samples per scan | 512 |
| Rotations per second | 10 |
| Range | 100 m |
| Horizontal FOV | `[0, 360)` degrees |
| Vertical FOV | -15 to -45 degrees, ring 0 at the upper angle |
| Tick trace budget | 5000 rays |
| Maximum rays per FOV frame | 1,000,000 |
| Maximum synchronous snapshot rays | 100,000 |
| Trace channel | Visibility, complex trace |
| Ignored-tag cache refresh | 1 second |
| Clock | Unix epoch nanoseconds |
| Range noise | Disabled |

Horizontal samples use a half-open interval, so a full scan contains 0 degrees but never duplicates it at 360 degrees. Each horizontal sample emits every configured channel on the game thread. `MaxTracesPerTick` must fit at least one complete channel set and is absolutely capped at 100,000. A Tick traces at most the remainder of one FOV frame, so frame events cannot form an overload storm.

When real time requests more samples than the budget permits, the current partial frame records its dropped rays. Additional complete frames are skipped arithmetically in O(1), not iterated ray by ray. The next published frame reports them through `SkippedFrameCount` and `SkippedRayCount`; the Actor also exposes cumulative `Get Total Dropped Ray Count` and `Get Total Skipped Frame Count` getters. Sequence-number gaps therefore intentionally identify skipped FOV frames.

`ApplyConfiguration` validates the proposed values before replacing the active configuration. Invalid channel/sample counts, FOVs, range, rate, noise values, frame budgets, synchronous snapshot budgets, or per-tick budgets are rejected and the previous valid configuration remains active. One FOV frame is capped at 1,000,000 rays; synchronous snapshots have a separate hard cap of 100,000 rays.

## Runtime API

Blueprint lifecycle functions are `StartScanning`, `StopScanning`, `ResetScan`, `IsScanning`, `ApplyConfiguration`, `ScanOnce`, `TryScanOnce`, `GetLatestFrame`, and `GetLatestWorldPoints`.

`TryScanOnce` is the recommended snapshot API because it returns an explicit error when the configured frame exceeds `MaxSynchronousSnapshotRays`. The legacy `ScanOnce` wrapper applies the same limit, logs the error, and returns an empty frame on failure. A successful snapshot publishes a complete static frame and leaves continuous scanning enabled or disabled exactly as it was. Static snapshot point offsets are zero.

`GetLatestWorldPoints` returns the actual noise-adjusted UE world hit positions captured with each valid return, in centimetres. They are stored alongside the latest frame internally, so moving Child Actors are not incorrectly transformed using only the frame-end pose.

`StopScanning` disables the Actor Tick and discards any partial frame. `StartScanning` always begins a fresh FOV frame with a new scheduling anchor. Use these as stop/start operations rather than pause/resume.

C++ can avoid copying large arrays:

```cpp
const FLidarSimFrame& Frame = LidarActor->GetLatestFrameRef();
LidarActor->OnFrameReadyNative().AddLambda(
    [](ALidarSimActor* Sensor, const FLidarSimFrame& NewFrame)
    {
        // Game-thread only. NewFrame is valid until the next published frame replaces it.
    });
```

Frame publication rejects reentrant `StartScanning`, `ScanOnce`, `ResetScan`, `ApplyConfiguration`, and manual `Tick` calls. `StopScanning` remains allowed so a listener can stop after receiving a frame. This keeps the native frame reference and Blueprint sequence number consistent for every listener.

## Frame and point contract

The core point cloud is an unordered, height-1 set of valid returns only. Misses and dropped work are represented by frame counters rather than placeholder points.

- `PositionMeters`: sensor-local ROS FLU, right-handed, +X forward, +Y left, +Z up, metres.
- `Intensity`: always exactly `0` in v1; `bIntensityValid` is always false.
- `Ring`: zero-based channel, exposed as `int32` to Blueprints but limited to the `uint16` semantic range. Ring 0 uses the upper vertical angle.
- `TimeOffsetNanoseconds`: non-negative scheduled acquisition offset from frame start.
- `DistanceMeters`, `AzimuthDegrees`, `ElevationDegrees`, and `HitActorName`: return metadata.
- `ScheduledRayCount = EmittedRayCount + DroppedRayCount`.
- `EmittedRayCount = valid returns + MissedRayCount`; dropped rays are never described as emitted.
- `SkippedFrameCount` and `SkippedRayCount` describe complete overloaded FOV frames omitted before the published frame.
- The frame records identity, sequence, clock domain, nanosecond start/end times, start/end sensor transforms, points, and scheduling/return counters.

For continuous scans, `FrameStartTimestampNanoseconds` is the first scheduled azimuth time and each point timestamp is `frame start + point offset`. The end timestamp is immediately after the final scheduled sample. `UnixEpoch` uses UTC epoch time; `SimulationTime` uses world time. `GetPointTimestampSeconds` converts this sum to the `double` seconds representation commonly consumed by ROS/HESAI adapters. Scheduled timestamps describe the ideal firing schedule; multiple samples processed in one UE Tick necessarily use the current Tick pose rather than reconstructing historical poses.

## Coordinates and HESAI adapters

Unreal sensor-local centimetres convert to the core ROS FLU representation as:

```text
(X_ros, Y_ros, Z_ros) = (X_ue, -Y_ue, Z_ue) / 100
```

The supplied HESAI native helper follows the vendor SDK axis formula:

```text
(X_hesai, Y_hesai, Z_hesai) = (-Y_ros, X_ros, Z_ros)
```

The inverse helpers are also Blueprint-callable. These mappings allow lossless adapters for `x/y/z/intensity/ring/timestamp`, but this plugin does **not** claim to simulate a particular HESAI model, calibration file, firing schedule, return mode, packet layout, PointCloud2 message, or UDP protocol. Coordinate convention references: [ROS REP-103](https://github.com/ros-infrastructure/rep/blob/master/rep-0103.rst) and [HESAI SDK coordinate calculation](https://github.com/HesaiTechnology/HesaiLidar_SDK_2.0/blob/534c707846a810e8211b93446f878dbf415f7000/libhesai/UdpParser/include/udp1_4_parser.h#L481-L497).

## Collision and performance

The trace query automatically ignores the sensor, its Owner, and every attached parent. It also ignores Actors with any configured ignored tag; the default list contains `LidarIgnore`. Attachment ignores are refreshed every frame. Tagged-Actor searches are cached and refreshed at `IgnoredTagRefreshIntervalSeconds` (default one second); `ScanOnce` forces an immediate refresh. Set the interval to zero when continuous scans must observe tag changes every frame.

Complex collision is accurate but can be expensive. Reduce channels, samples, rotation rate, range, or `MaxTracesPerTick` when profiling demands it. All line traces are synchronous and occur on the game thread. Optional Gaussian distance noise uses a deterministic `RandomSeed`; it is off by default.

## Tests and packaging

With the project editor target built, run:

```powershell
UnrealEditor-Cmd.exe <YourProject>.uproject -unattended -nop4 -nosplash -nullrhi -nosound -stdout -FullStdOutLogOutput -ExecCmds="Automation RunTests StartsWith:LidarSim;Now;Quit"
```

To package the plugin independently:

```powershell
RunUAT.bat BuildPlugin -Plugin="<Project>/Plugins/LidarSim/LidarSim.uplugin" -Package="<Output>/LidarSim" -TargetPlatforms=Win64 -StrictIncludes -Rocket
```

## Roadmap

1. Physically meaningful intensity using material response and incidence angle.
2. An independent GPU LiDAR backend.
3. Independent active/passive echo backends.

## Independence

The scan scheduler, coordinate conversions, timestamp handling, noise model, and UE line traces are implemented inside this plugin. No third-party source code, binary library, simulator module, ROS library, or vendor SDK is included or linked.

---

## 简体中文

`LidarSim` 是一个独立的 UE 5.5 Runtime 插件，提供基于 CPU Line Trace 的 LiDAR Actor。运行时模块只依赖 Unreal Engine 的 `Core`、`CoreUObject` 和 `Engine`，不依赖其他仿真器插件或设备厂商 SDK。

## 安装与使用

1. 将本目录复制到 `<项目目录>/Plugins/LidarSim/`。如果 IDE 需要，请重新生成项目文件。
2. 打开项目。插件默认启用，也可以在 **编辑 > 插件 > Sensors > LidarSim** 中确认。
3. 确保需要扫描的物体会阻挡所配置的 Trace Channel，默认使用 `Visibility`。

### 推荐方式：Child Actor Component

在车辆或其他移动 Actor 上使用 UE 内置的 `Child Actor Component` 即可，不需要额外封装组件：

1. 打开车辆或其他移动 Actor 的蓝图，添加一个 **Child Actor** 组件。
2. 将 **Child Actor Class** 设置为 `LidarSimActor`，也可以设置为保存了常用 LiDAR 默认参数的蓝图子类。
3. 设置 Child Actor 组件的相对位置、旋转或 Socket。箭头方向代表 LiDAR 的 +X 前方。
4. 在 **Child Actor Template** 中配置 LiDAR 参数。如果编辑器没有显示所需字段，可以在 LiDAR 蓝图子类中设置默认值。
5. 运行时通过 **Get Child Actor -> Cast To LidarSimActor** 获取传感器，绑定 `On Frame Ready`，然后调用 `Get Latest Frame` 或 `Get Latest World Points`。

LiDAR 本身仍然是独立的 `ALidarSimActor`。`Child Actor Component` 只负责创建、挂接并让它跟随父 Actor，父级的平移和旋转会自动继承。

也可以将 `LidarSimActor` 直接放入关卡，通过 **World Outliner** 拖到另一个 Actor 下，或者使用 C++ 挂接：

```cpp
LidarActor->AttachToActor(
    MovingActor,
    FAttachmentTransformRules::KeepRelativeTransform,
    SocketName);
```

Actor 默认自动开始扫描，在 `PostPhysics` 阶段 Tick，并将附着父级设置为 Tick 前置依赖。推荐的蓝图流程是在 `On Frame Ready` 中接收传感器与序列号，仅在确实需要完整点数组时调用 `Get Latest Frame`，从而避免事件广播时复制整帧点云。

## 默认配置

| 参数 | 默认值 |
| --- | ---: |
| 通道数 | 16 |
| 每帧水平采样数 | 512 |
| 每秒旋转圈数 | 10 |
| 最大量程 | 100 m |
| 水平 FOV | `[0, 360)` 度 |
| 垂直 FOV | -15 到 -45 度，Ring 0 位于上方角度 |
| 每 Tick 射线预算 | 5000 条 |
| 单个 FOV 帧最大射线数 | 1,000,000 条 |
| 同步快照最大射线数 | 100,000 条 |
| Trace Channel | Visibility，复杂碰撞 |
| 忽略标签缓存刷新周期 | 1 秒 |
| 时钟 | Unix Epoch 纳秒 |
| 距离噪声 | 关闭 |

水平采样采用半开区间，因此完整扫描包含 0 度但不会在 360 度重复。每个水平采样会在游戏线程上依次发射所有通道。`MaxTracesPerTick` 必须至少容纳一个完整通道组，且硬上限为 100,000。单次 Tick 最多处理当前 FOV 帧剩余的射线，不会因为过载连续广播大量帧事件。

当真实时间需要处理的采样数超过 Tick 预算时，当前部分帧会记录丢弃射线。额外错过的完整 FOV 帧通过 O(1) 算术直接跳过，不会逐条遍历射线。下一次发布的帧通过 `SkippedFrameCount` 和 `SkippedRayCount` 报告这些跳帧；Actor 还提供累计的 `Get Total Dropped Ray Count` 和 `Get Total Skipped Frame Count`。因此，序列号不连续代表确实跳过了 FOV 帧。

`ApplyConfiguration` 会先验证新配置，只有验证通过后才替换当前有效配置。无效的通道数、采样数、FOV、量程、转速、噪声参数、帧预算、同步快照预算或 Tick 预算都会被拒绝，上一份有效配置保持不变。单个 FOV 帧最多允许 1,000,000 条射线，同步快照另有 100,000 条射线的硬上限。

## 运行时 API

蓝图生命周期接口包括 `StartScanning`、`StopScanning`、`ResetScan`、`IsScanning`、`ApplyConfiguration`、`ScanOnce`、`TryScanOnce`、`GetLatestFrame` 和 `GetLatestWorldPoints`。

推荐使用 `TryScanOnce` 获取同步快照，因为当配置帧超过 `MaxSynchronousSnapshotRays` 时，它会返回明确错误。旧的 `ScanOnce` 包装接口使用相同限制，失败时记录错误并返回空帧。成功的快照会发布完整静态帧，并且不会改变连续扫描原来的启停状态。静态快照中所有点的时间偏移均为零。

`GetLatestWorldPoints` 返回采样时保存的、已经应用距离噪声的 UE 世界坐标命中点，单位为厘米。这些世界点会与最新帧同时保存，因此移动中的 Child Actor 不会错误地只使用帧结束姿态重新换算整帧点云。

`StopScanning` 会禁用 Actor Tick 并丢弃未完成帧。`StartScanning` 总是从新的 FOV 帧和新的调度时间锚点开始，因此这两个接口应被视为停止/重新开始，而不是暂停/恢复。

C++ 可以通过只读引用避免复制大型数组：

```cpp
const FLidarSimFrame& Frame = LidarActor->GetLatestFrameRef();
LidarActor->OnFrameReadyNative().AddLambda(
    [](ALidarSimActor* Sensor, const FLidarSimFrame& NewFrame)
    {
        // 仅限游戏线程；引用在下一帧发布并替换数据前有效。
    });
```

发布帧的回调过程中会拒绝重入调用 `StartScanning`、`ScanOnce`、`ResetScan`、`ApplyConfiguration` 和手动 `Tick`。仍允许调用 `StopScanning`，以便监听器在收到一帧后停止扫描。这样可以保证原生帧引用和蓝图序列号对所有监听器保持一致。

## 帧与点数据约定

核心点云是无序、`height=1`、只保存有效回波的点集。未命中和丢弃工作通过帧统计计数表示，不创建占位点。

- `PositionMeters`：传感器局部 ROS FLU 右手坐标系，+X 向前、+Y 向左、+Z 向上，单位为米。
- `Intensity`：v1 始终为 `0`，同时 `bIntensityValid` 始终为 false。
- `Ring`：从零开始的通道号。蓝图中公开为 `int32`，但语义范围限制为 `uint16`；Ring 0 使用上方垂直角。
- `TimeOffsetNanoseconds`：相对于帧开始时间的非负计划采样偏移。
- `DistanceMeters`、`AzimuthDegrees`、`ElevationDegrees` 和 `HitActorName`：回波元数据。
- `ScheduledRayCount = EmittedRayCount + DroppedRayCount`。
- `EmittedRayCount = 有效回波数 + MissedRayCount`；丢弃射线不计为已发射。
- `SkippedFrameCount` 和 `SkippedRayCount` 表示本次发布前因过载跳过的完整 FOV 帧。
- 帧还保存标识、序列号、时钟域、纳秒起止时间、传感器起止 Transform、点数组及相关统计值。

连续扫描中，`FrameStartTimestampNanoseconds` 是第一个计划方位角的时间，每个点的时间戳等于“帧开始时间 + 点偏移”。帧结束时间位于最后一个计划采样之后。`UnixEpoch` 使用 UTC Epoch 时间，`SimulationTime` 使用世界时间。`GetPointTimestampSeconds` 将纳秒时间转换为 ROS/HESAI 适配器常用的 `double` 秒。计划时间戳描述理想发射时序；同一 UE Tick 内处理的多个采样会使用当前 Tick 姿态，不会重建历史姿态。

## 坐标与 HESAI 适配

UE 传感器局部厘米坐标转换到核心 ROS FLU 坐标：

```text
(X_ros, Y_ros, Z_ros) = (X_ue, -Y_ue, Z_ue) / 100
```

提供的 HESAI Native 辅助转换遵循厂商 SDK 的轴向公式：

```text
(X_hesai, Y_hesai, Z_hesai) = (-Y_ros, X_ros, Z_ros)
```

逆向转换同样可以在蓝图中调用。这些映射可以无损适配 `x/y/z/intensity/ring/timestamp` 字段，但插件**不宣称**模拟任何具体 HESAI 型号、标定文件、发射时序、回波模式、数据包格式、PointCloud2 消息或 UDP 协议。坐标约定参考：[ROS REP-103](https://github.com/ros-infrastructure/rep/blob/master/rep-0103.rst) 和 [HESAI SDK 坐标计算](https://github.com/HesaiTechnology/HesaiLidar_SDK_2.0/blob/534c707846a810e8211b93446f878dbf415f7000/libhesai/UdpParser/include/udp1_4_parser.h#L481-L497)。

## 碰撞与性能

Trace Query 会自动忽略传感器自身、Owner 和所有附着父级，也会忽略带有任一配置标签的 Actor，默认忽略标签为 `LidarIgnore`。每帧都会刷新附着关系；带标签 Actor 的查询结果会缓存，并按 `IgnoredTagRefreshIntervalSeconds` 刷新，默认一秒。`ScanOnce` 会强制立即刷新。如果连续扫描必须每帧感知标签变化，可将刷新周期设为零。

复杂碰撞更准确，但开销也更高。性能不足时可降低通道数、采样数、旋转速度、量程或 `MaxTracesPerTick`。所有 Line Trace 都是同步执行并发生在游戏线程。可选的高斯距离噪声使用确定性的 `RandomSeed`，默认关闭。

## 测试与打包

项目的 Editor Target 构建完成后，可以运行：

```powershell
UnrealEditor-Cmd.exe <YourProject>.uproject -unattended -nop4 -nosplash -nullrhi -nosound -stdout -FullStdOutLogOutput -ExecCmds="Automation RunTests StartsWith:LidarSim;Now;Quit"
```

独立打包插件：

```powershell
RunUAT.bat BuildPlugin -Plugin="<Project>/Plugins/LidarSim/LidarSim.uplugin" -Package="<Output>/LidarSim" -TargetPlatforms=Win64 -StrictIncludes -Rocket
```

## Roadmap

1. 基于材质响应与入射角的物理强度模型。
2. 独立 GPU LiDAR 后端。
3. 独立主动/被动 Echo 后端。

## 独立性

扫描调度、坐标转换、时间戳、噪声模型和 UE Line Trace 均在本插件内部实现。插件不包含或链接任何第三方源码、二进制库、仿真器模块、ROS 库或设备厂商 SDK。
