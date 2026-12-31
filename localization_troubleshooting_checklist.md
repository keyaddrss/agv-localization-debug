# AGV 定位模块调试检查清单（echiev Localization）

**适用版本**：localization V206.901.000.002 + localization.cfg + lidar_localization_hardware.cfg  
**站点**：tiancheng_3  
**目标**：快速定位「导航/路径/定位」类问题（丢定位、跳变、航向偏差、时间同步失败、地图外等）

---

## 一、启动与配置检查（必做）

| 序号 | 检查项 | 正常值 / 方法 | 异常处理 |
|------|--------|---------------|----------|
| 1.1 | 配置文件能否打开 | 日志无 `Open localization config file(%s) fail` | 检查路径权限、文件是否存在 |
| 1.2 | `iOnCar` | 1（实车）或 0（仿真） | 仿真与实车参数混用会导致时间/外参错误 |
| 1.3 | 地图文件是否存在 | `NewGlobalMap.pcd`、`intensity.jpg`、`keycloudmap.bin`、`hdmap.bin` | 缺失会导致 `Read key frame map data fail` 或 `Read HD map origin error` |
| 1.4 | 地图原点参数 | `dOriLonInCloudMap=113.0077939733`<br>`dOriLatInCloudMap=23.1163297410`<br>`fOriHeadingInCloudMap=-173.125153` | 与实际站点不符会导致全局坐标偏移 |
| 1.5 | NDT 分辨率 | `fNdtResolution = 2.0` | 过大匹配粗糙，过小计算慢且易发散 |
| 1.6 | 点云降采样 | `fLeafSize = 0.25` | 过大会丢细节，过小计算量大 |
| 1.7 | ROI 范围 | `fCloudRoi = 30.0` | 现场环境变化大时可适当调整 |
| 1.8 | 横向位移阈值 | `fLateralDisTh = 0.12` | 过严易频繁报警，过松掩盖真实偏差 |
| 1.9 | 时间相关阈值 | `iMaxNoImuTime=100ms`<br>`iMaxMatchTimeDiff=10ms`<br>`iMaxLidarDelayTime=1000ms` | 超时会触发 `imu and lidar time span ... out of range` |
| 1.10 | IMU 到质心外参 | `fImuToCentroidX/Y/Angle` | 与硬件实际安装不一致会导致融合偏差 |
| 1.11 | 双雷达端口与类型 | Head:2412 / Tail:2414<br>`iLidarType=48`、`iPacketNumOfFrame=180` | 端口冲突或类型错误导致无点云 |
| 1.12 | 激光外参 | `fLidarRMatrix`、`flidar2imu_angle/X/Y` | 外参错误是定位跳变最常见原因之一 |

**日志位置**：`/etc/ulog/localization/ulog.log`（或 cfg 中指定路径）  
**关键 tag**：`ecv.loc.main`、`ecv.loc.location_process`

---

## 二、传感器与数据流检查

| 序号 | 检查项 | 正常现象 | 常见故障与排查 |
|------|--------|----------|----------------|
| 2.1 | IMU 数据到达 | 无 `open imu_file failed!`，有 `lidar localization init, recv imu data` | 检查 IMU 驱动、队列 `g_ImuObjectQueue`、互斥锁 |
| 2.2 | 前后雷达点云 | Head/Tail 线程创建成功，无 `Create StartHeadLidar/StartTailLidar Thread failed` | 端口、组播、驱动初始化错误 |
| 2.3 | 激光-IMU 时间同步 | `LocalizationProcess: Get Location Done`，时间差在阈值内 | 超时 → 检查时钟源、驱动时间戳、`iMaxMatchTimeDiff` |
| 2.4 | 点云有效性 | 有有效点数，ROI 内有足够特征 | 空点云 / 全是噪点 → 检查滤波、高度、ROI |
| 2.5 | CAN 速度 | `GetCanSpeed` 正常 | 速度异常影响融合与里程计 |

---

## 三、匹配与定位结果检查（核心）

| 序号 | 检查项 | 日志关键词 / 正常值 | 异常处理建议 |
|------|--------|---------------------|--------------|
| 3.1 | NDT / OMP-NDT 匹配 | `final use ndt1/ndt2, fitness...`<br>`GetPoseByMatch ... fitness = %f` | fitness 过高 → 初始位姿差或地图不匹配；过低也可能是点数太少 |
| 3.2 | 有效点比例 | `fVPRatio1 / fVPRatio3` | 过低说明当前点云与地图重叠差，检查地图更新或环境变化 |
| 3.3 | 横向误差 | `CoutLateralError`、阈值 `fLateralDisTh=0.12` | 持续超阈值 → 外参、地图原点、地面特征变化 |
| 3.4 | 航向误差 | `lidar heading = %f, imu heading = %f, error = %f`<br>`use imu heading !!!` | 激光航向不可信时会切 IMU，检查激光外参与 NDT 收敛 |
| 3.5 | 是否在地图内 | `~~~~~~~~ location out of map !!!` | 检查全局地图覆盖范围、原点、车辆是否真的跑出建图区域 |
| 3.6 | 里程计误差 | `lidar odometry error is big!!!` | 检查关键帧密度、匹配失败、运动过快 |
| 3.7 | 二次匹配 | `SecondMatch` 相关日志 | 主匹配失败后的补偿手段，关注是否频繁触发 |
| 3.8 | 分块地图加载 | `wait get new block map!!!`<br>`Read key frame map successfully, num = %d` | 分块切换失败会导致局部无地图 |

---

## 四、线程与资源检查

| 线程 | 对应函数 | 常见错误日志 |
|------|----------|--------------|
| 主定位 | `iLocationProcessInit` | `Init config params error !!!` |
| 激光里程计 | `LidarOdometryThread` | `Lidar odometry thread error !!!` / `LidarOdometry: init params error!!!` |
| 关键帧 | `KeyFrameThread` | `Key frame thread error !!!` / `KeyFrame: init params error!!!` |
| 二次匹配 | `SecondMatchThread` | `Second Match thread error !!!` |
| 分块地图 | `ReadBlockMapThread` | `ReadBlockMap` 相关 fail |
| 地图更新 | `MapAutoUpdateThread` | `Map auto update thread error !!!` |
| 数据融合 | `CDataFusion::FusionProcess` | `Data Fusion thread error !!!` / `DataFusion: init params error!!!` |
| 雷达驱动 | `StartHeadLidar` / `StartTailLidar` | `Create ... Thread failed` / `Driver Initialize Error...` |

---

## 五、地图与结果文件检查

| 文件 | 路径（cfg） | 检查点 |
|------|-------------|--------|
| 全局点云 | `/etc/echiev/localization/map/NewGlobalMap.pcd` | 点数、范围是否覆盖运行区域（你提供的版本约 24 万点） |
| 强度图 | `intensity.jpg` | 用于可视化与部分匹配 |
| 关键帧地图 | `keycloudmap.bin` | 读取失败会严重影响定位 |
| HD Map | `/etc/echiev/hdmap/hdmap.bin` | `Read HD map origin error` |
| 结果输出 | `/etc/echiev/localization/result/` | `refer.pcd`、`current.pcd`、`eva.txt`、`alleva.txt`、`kf.jpg` 可用于离线分析 |

**离线分析建议**：
1. 对比 `refer.pcd` 与 `current.pcd` 看匹配质量
2. 看 `eva.txt` / `alleva.txt` 中的误差统计
3. 用 `kf.jpg` 检查关键帧轨迹是否合理

---

## 六、快速决策树（常见现象）

**现象 A：启动后一直无定位 / 初始化失败**
1. 查配置文件能否打开、地图文件是否存在
2. 查 IMU / 雷达线程是否创建成功
3. 查 `InitOriLoc` / `JudgeFusionInit` 日志

**现象 B：定位跳变 / 横向误差大**
1. 检查激光-IMU 外参（`fLidarRMatrix`、`flidar2imu_*`、`fImuToCentroid*`）
2. 检查 NDT fitness 与 VPRatio
3. 检查地图是否过期或环境变化大
4. 临时降低 `fLateralDisTh` 观察是否仍跳变

**现象 C：频繁 “time span out of range”**
1. 检查系统时间同步
2. 调整 `iMaxMatchTimeDiff` / `iMaxLidarDelayTime`
3. 检查驱动时间戳是否单调

**现象 D：location out of map**
1. 确认车辆是否真的在建图范围外
2. 检查地图原点经纬度与航向
3. 检查分块地图是否正确加载

**现象 E：只用 IMU 航向**
- 激光匹配质量差，系统降级到 IMU。优先修复匹配（外参、地图、点云质量）

---

## 七、调试建议参数调整顺序（谨慎）

1. **先确认硬件与外参正确**（最重要）
2. 时间同步阈值
3. NDT 分辨率 / LeafSize / ROI
4. 横向误差阈值
5. 是否启用纯激光定位路段（`iUseLidarLoc` + `fPointOfLidarLoc`）

---

## 八、与数字孪生 / 仿真的衔接

- `iOnCar = 0` 时进入仿真模式
- 可用同一套地图 + 配置在仿真中复现问题
- 结果目录下的 pcd / txt 可导入仿真或离线分析工具做对比
