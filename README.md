# AGV Localization Debug Tools (echiev)

AGV 定位调试工具集，面向 echiev localization（V206）系统。

## 内容

| 文件 | 说明 |
|------|------|
| `localization_troubleshooting_checklist.md` | 定位问题排查检查清单（启动配置、传感器、匹配、线程、决策树） |
| `localization_key_functions.md` | 定位二进制关键符号与函数列表 |
| `auto_calib_lidar_imu.py` | 激光–IMU 外参自动标定（网格搜索 + L-BFGS-B） |
| `lidar_udp_zhang_calib.py` | 雷达 UDP 接收 + 张正友思想多视角位置标定 |

## 快速开始

### 1. 排查清单

直接打开 `localization_troubleshooting_checklist.md`，按现象对照排查。

### 2. 激光-IMU 外参标定

```bash
# 演示模式
python3 auto_calib_lidar_imu.py --demo

# 指定配置与结果目录
python3 auto_calib_lidar_imu.py \
  --hw-cfg /path/to/lidar_localization_hardware.cfg \
  --loc-cfg /path/to/localization.cfg \
  --result-dir /path/to/result \
  --mode both
```

依赖：`numpy`，可选 `scipy`。

### 3. 雷达 UDP + 多视角位置标定

```bash
# 演示（模拟点云）
python3 lidar_udp_zhang_calib.py --demo --views 5

# 真实雷达（Head 端口 2412）
python3 lidar_udp_zhang_calib.py --port 2412 --views 6 --board-w 1.0 --board-h 0.8
```

说明：经典张正友法针对相机；本脚本将多视角思想迁移到激光雷达平面靶标标定。

## 适用配置参考

- `lidar_localization_hardware.cfg`：`flidar2imu_angle/X/Y`、`fLidarRMatrix`
- `localization.cfg`：`fImuToCentroid*`、`fLateralDisTh`、`fNdtResolution`
- 双雷达端口：Head 2412 / Tail 2414

## 许可

内部调试工具，按需使用。
