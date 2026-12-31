# Localization 二进制关键符号与函数列表

**文件**：`localization` (AArch64 ELF, echiev V206.901.000.002)  
**提取时间**：2026-12-31  
**用途**：AGV 定位模块调试参考

---

## 1. 整体架构概览（从符号推断）

主要类 / 模块：

| 模块 | 主要类 / 线程 | 职责 |
|------|---------------|------|
| 配置与公共 | `LocalizationConfigInit`, `GetLocalizationParam`, `CommonInit`, `Comm_Init` | 读取 cfg、初始化 |
| 激光里程计 | `CLidarOdometry` + `LidarOdometryThread` | 点云预处理、关键帧、局部匹配 |
| 关键帧地图 | `CKeyFrame` + `KeyFrameThread` | 关键帧构建/匹配、横向误差、图像标记 |
| 二次匹配 | `CSecondMatch` + `SecondMatchThread` | 二次精匹配 |
| 数据融合 | `CDataFusion` | IMU + 激光 + CAN 速度融合、状态更新 |
| 点云匹配器 | `CloudMatcher` | NDT / OMP-NDT / ICP / VGICP |
| 分块地图 | `CReadBlockMap` + `ReadBlockMapThread` | 动态加载分块点云地图 |
| 地图自动更新 | `CMapAutoUpdate` + `MapAutoUpdateThread` | 关键帧地图更新 |
| 主流程 | `iLocationProcessInit` / `LocationProcessDeInit` | 定位进程初始化与退出 |

匹配算法支持：
- `match_ndt`
- `match_ompndt`（OpenMP 加速 NDT）
- `match_icp`
- `match_vgicp`
- 统一入口：`CloudMatcher::Match(..., MATCH_TYPE, ...)`

---

## 2. 关键函数列表（按模块）

### 2.1 初始化与配置
- `CommonInit()`
- `Comm_Init`
- `LocalizationConfigInit`
- `GetLocalizationParam`
- `iLocationProcessInit()`
- `LocationProcessDeInit()`

### 2.2 激光里程计 CLidarOdometry
- `CLidarOdometry::CLidarOdometry()`
- `CLidarOdometry::InitParams()`
- `CLidarOdometry::InitOriLoc()`
- `CLidarOdometry::InitLocJudgment()`
- `CLidarOdometry::LidarOdometryProcess(_STR_IMU, unsigned long long)`
- `CLidarOdometry::GetPoseByMatch()`
- `CLidarOdometry::GetPoseToLastFrame(...)`
- `CLidarOdometry::GetCurrentLoc()`
- `CLidarOdometry::LookupReferPointCloud()`
- `CLidarOdometry::ReadKeyFrameMap(char*)`
- `CLidarOdometry::CreateKeyFrameMap()`
- `CLidarOdometry::SaveKeyFrame()`
- `CLidarOdometry::KalmanFilterProcess(...)`
- `CLidarOdometry::DisplancementJudge(...)`
- `CLidarOdometry::CoutLateralError()`
- `CLidarOdometry::ShowLocalizationResult()`
- `CLidarOdometry::LidarLocToLonLat(...)`
- `LidarOdometry(void*)` / `LidarOdometryThread()` / `LidarOdometryDeInit()`

### 2.3 关键帧 CKeyFrame
- `CKeyFrame::InitParams()`
- `CKeyFrame::KeyFrameProcess()`
- `CKeyFrame::GetPoseByMatch()`
- `CKeyFrame::GetPoseByMatchWithGlobalMap()`
- `CKeyFrame::GetPoseToLastFrame(...)`
- `CKeyFrame::PointCloudPreprocess(...)`
- `CKeyFrame::FilterLocation(...)`
- `CKeyFrame::DisplancementJudge(...)`
- `CKeyFrame::CoutLateralError(...)`
- `CKeyFrame::WriteKeyFrameMap(...)`
- `CKeyFrame::ShowLocalizationResult()`
- `KeyFrame(void*)` / `KeyFrameThread()`

### 2.4 二次匹配 CSecondMatch
- `CSecondMatch::InitParams()`
- `CSecondMatch::SecondMatchProcess(_STR_IMU, unsigned long long)`
- `CSecondMatch::PointCloudPreprocess(...)`
- `CSecondMatch::GetImuLoc(...)`
- `SecondMatch(void*)` / `SecondMatchThread()` / `SecondMatchDeInit()`

### 2.5 数据融合 CDataFusion
- `CDataFusion::InitParams()`
- `CDataFusion::FusionProcess()`
- `CDataFusion::FusionWithLidar(...)`
- `CDataFusion::UpdateState(...)`
- `CDataFusion::GetIMULidarData()`
- `CDataFusion::CorrectRollPitch()`
- `CDataFusion::SendFusionLocResult()`
- `CDataFusion::JudgeFusionInit()`
- `DataFusionDeInit()`

### 2.6 点云匹配 CloudMatcher
- `CloudMatcher::Match(..., MATCH_TYPE, int)`
- `CloudMatcher::match_ndt(...)`
- `CloudMatcher::match_ompndt(...)`
- `CloudMatcher::match_icp(...)`
- `CloudMatcher::match_vgicp(...)`
- `CloudMatcher::getMatchScore(...)`
- `CloudMatcher::GetValidPointRatio()`
- `CloudMatcher::SetResolution(double)`
- `CloudMatcher::SetFinalNumIteration(int)`

### 2.7 地图相关
- `CReadBlockMap::InitParams()` / `UpdateBlockMap(...)` / `ReadBlockMap(void*)`
- `CMapAutoUpdate::InitParams()` / `CreateKeyFrameMap()` / `ReadKeyFrameMap(...)`
- `ReadHDMapOrigin`
- `SetNewBlockMap` / `GetNewBlockMap`
- `SetNewKeyFrames` / `GetNewKeyFrames`

### 2.8 线程入口
- `LidarOdometryThread()`
- `KeyFrameThread()`
- `SecondMatchThread()`
- `ReadBlockMapThread()`
- `MapAutoUpdateThread()`
- `StartHeadLidar(void*)` / `StartTailLidar(void*)`
- `RefreshLidarPointCloud(void*)`

---

## 3. 重要全局 / 互斥相关（调试用）
- `s_IMU_Mutex`, `s_Lidar_Mutex`, `s_Map_Mutex`, `s_BlockMap_Mutex`
- `s_Lidar_Locate_Mutex`, `s_Second_Match_Mutex`
- `s_isNewBlockMap`, `s_iSecondMatchExit`, `s_iReadBlockMapExit`
- `s_iUseImu1`, `s_strCurIMULoc`, `s_strCurrentImu`

---

## 4. 完整符号文件
完整提取的关键函数见同目录：`localization_key_functions.txt`（约 130 条）

可用命令继续扩展：
```bash
nm -C localization | grep -E ' T ' | grep -E '你的关键词'
```
