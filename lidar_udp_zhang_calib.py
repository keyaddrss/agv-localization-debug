#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
雷达 UDP 数据接收 + 张正友思想（多视角平面靶标）自动标定位置

经典张正友标定法针对相机；本脚本将多视角思想迁移到激光雷达：
1. UDP 接收雷达点云
2. 点云中检测标定板（平面 RANSAC）
3. 多视角板位姿 → 优化雷达相对车体/IMU 外参

用法：
  python3 lidar_udp_zhang_calib.py --demo --views 5
  python3 lidar_udp_zhang_calib.py --port 2412 --views 6
"""

import socket
import struct
import time
import argparse
import json
from pathlib import Path
from typing import List, Tuple, Optional, Dict
import numpy as np

try:
    from scipy.optimize import least_squares
    HAS_SCIPY = True
except ImportError:
    HAS_SCIPY = False


class LidarUDPReceiver:
    def __init__(self, port=2412, bind_ip='0.0.0.0', packet_size=1248, timeout=1.0):
        self.port = port
        self.bind_ip = bind_ip
        self.packet_size = packet_size
        self.timeout = timeout
        self.sock = None

    def start(self):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            self.sock.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP,
                                 struct.pack('4sL', socket.inet_aton('239.255.0.1'), socket.INADDR_ANY))
        except Exception:
            pass
        self.sock.bind((self.bind_ip, self.port))
        self.sock.settimeout(self.timeout)
        print(f'[UDP] 监听 {self.bind_ip}:{self.port}')

    def stop(self):
        if self.sock:
            self.sock.close()
            self.sock = None

    def recv_packet(self):
        try:
            data, addr = self.sock.recvfrom(self.packet_size + 100)
            return data
        except socket.timeout:
            return None
        except Exception as e:
            print(f'[UDP] 接收错误: {e}')
            return None

    def collect_points_demo(self, n_frames=5):
        print('[DEMO] 生成模拟点云（含一块标定板）...')
        gx = np.random.uniform(-10, 10, 2000)
        gy = np.random.uniform(-5, 15, 2000)
        gz = np.zeros(2000) + np.random.randn(2000) * 0.02
        ground = np.stack([gx, gy, gz], axis=1)
        board_w, board_h = 1.0, 0.8
        u = np.random.uniform(-board_w/2, board_w/2, 800)
        v = np.random.uniform(-board_h/2, board_h/2, 800)
        board = np.stack([u, np.full_like(u, 4.0), v + 0.6], axis=1)
        board += np.random.randn(*board.shape) * 0.01
        return np.vstack([ground, board]).astype(np.float64)


def parse_robosense_msop_simple(packet: bytes):
    # TODO: 按具体型号补全 MSOP 解析
    return []


def fit_plane_ransac(points, thresh=0.03, max_iter=500):
    if len(points) < 50:
        raise ValueError('点太少，无法拟合平面')
    best_inliers = None
    best_n, best_d = None, None
    n_pts = len(points)
    for _ in range(max_iter):
        idx = np.random.choice(n_pts, 3, replace=False)
        p1, p2, p3 = points[idx]
        n = np.cross(p2 - p1, p3 - p1)
        norm = np.linalg.norm(n)
        if norm < 1e-6:
            continue
        n = n / norm
        d = -np.dot(n, p1)
        dist = np.abs(points @ n + d)
        inliers = points[dist < thresh]
        if best_inliers is None or len(inliers) > len(best_inliers):
            best_inliers = inliers
            best_n, best_d = n, d
    if best_inliers is None or len(best_inliers) < 30:
        raise RuntimeError('未找到可靠平面（标定板？）')
    c = best_inliers.mean(axis=0)
    u, s, vh = np.linalg.svd(best_inliers - c)
    n = vh[-1, :]
    n = n / np.linalg.norm(n)
    d = -np.dot(n, c)
    return n, d, best_inliers


def estimate_board_pose(inlier_pts, normal, board_size=(1.0, 0.8)):
    center = inlier_pts.mean(axis=0)
    z_axis = normal
    tmp = np.array([1.0, 0.0, 0.0]) if abs(z_axis[0]) < 0.9 else np.array([0.0, 1.0, 0.0])
    x_axis = np.cross(tmp, z_axis)
    x_axis /= np.linalg.norm(x_axis)
    y_axis = np.cross(z_axis, x_axis)
    R = np.stack([x_axis, y_axis, z_axis], axis=1)
    return {'R': R, 't': center, 'center': center, 'normal': normal, 'n_points': len(inlier_pts)}


def rotation_matrix_to_euler_zyx(R):
    sy = np.sqrt(R[0, 0]**2 + R[1, 0]**2)
    if sy > 1e-6:
        yaw = np.arctan2(R[1, 0], R[0, 0])
        pitch = np.arctan2(-R[2, 0], sy)
        roll = np.arctan2(R[2, 1], R[2, 2])
    else:
        yaw = np.arctan2(-R[0, 1], R[1, 1])
        pitch = np.arctan2(-R[2, 0], sy)
        roll = 0.0
    return np.array([yaw, pitch, roll])


def euler_zyx_to_R(yaw, pitch, roll):
    cy, sy = np.cos(yaw), np.sin(yaw)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cr, sr = np.cos(roll), np.sin(roll)
    return np.array([
        [cy*cp, cy*sp*sr - sy*cr, cy*sp*cr + sy*sr],
        [sy*cp, sy*sp*sr + cy*cr, sy*sp*cr - cy*sr],
        [-sp, cp*sr, cp*cr]
    ])


def calibrate_extrinsic_multi_view(board_poses_lidar, board_poses_vehicle=None, init_extrinsic=None):
    if len(board_poses_lidar) < 2:
        raise ValueError('至少需要 2 个不同视角的标定板观测')
    if init_extrinsic is not None:
        R0 = init_extrinsic[:3, :3]
        t0 = init_extrinsic[:3, 3]
    else:
        R0 = np.eye(3)
        t0 = np.zeros(3)
    euler0 = rotation_matrix_to_euler_zyx(R0)
    x0 = np.hstack([euler0, t0])

    def residual(x):
        R = euler_zyx_to_R(*x[:3])
        t = x[3:]
        res = []
        for i, pose in enumerate(board_poses_lidar):
            c_veh = R @ pose['center'] + t
            n_veh = R @ pose['normal']
            res.append(c_veh[2] - 0.6)
            res.append(np.linalg.norm(n_veh[:2]) - 1.0)
            if board_poses_vehicle is not None and i < len(board_poses_vehicle):
                res.extend((c_veh - board_poses_vehicle[i]['center']).tolist())
        return np.array(res)

    if HAS_SCIPY:
        opt = least_squares(residual, x0, method='lm')
        x_opt = opt.x
        cost = opt.cost
    else:
        centers = np.array([p['center'] for p in board_poses_lidar])
        t_opt = -centers.mean(axis=0) + np.array([0, 0, 0.6])
        x_opt = np.hstack([euler0, t_opt])
        cost = float(np.linalg.norm(residual(x_opt)))

    R_opt = euler_zyx_to_R(*x_opt[:3])
    t_opt = x_opt[3:]
    euler_deg = np.degrees(x_opt[:3])
    return {
        'R': R_opt, 't': t_opt,
        'euler_deg': {'yaw': euler_deg[0], 'pitch': euler_deg[1], 'roll': euler_deg[2]},
        'translation': {'x': float(t_opt[0]), 'y': float(t_opt[1]), 'z': float(t_opt[2])},
        'cost': float(cost), 'n_views': len(board_poses_lidar)
    }


def run_calibration(args):
    print('=' * 60)
    print('  雷达 UDP + 张正友思想 自动位置标定')
    print('=' * 60)
    receiver = LidarUDPReceiver(port=args.port, bind_ip=args.bind)
    board_poses = []

    if args.demo:
        print('\n[模式] DEMO（模拟点云，无需真实雷达）')
        for i in range(args.views):
            cloud = receiver.collect_points_demo()
            noise_R = euler_zyx_to_R(
                np.deg2rad(np.random.uniform(-5, 5)),
                np.deg2rad(np.random.uniform(-2, 2)),
                np.deg2rad(np.random.uniform(-2, 2)))
            cloud = (noise_R @ cloud.T).T + np.random.randn(3) * 0.05
            try:
                n, d, inliers = fit_plane_ransac(cloud, thresh=0.05)
                if abs(n[2]) > 0.5:
                    cloud2 = cloud[cloud[:, 2] > 0.2]
                    n, d, inliers = fit_plane_ransac(cloud2, thresh=0.04)
                pose = estimate_board_pose(inliers, n, board_size=(args.board_w, args.board_h))
                board_poses.append(pose)
                print(f"  视角 {i+1}: 板中心 = {pose['center'].round(3)}, 内点={pose['n_points']}")
            except Exception as e:
                print(f'  视角 {i+1} 失败: {e}')
    else:
        print(f'\n[模式] 真实 UDP 端口 {args.port}')
        receiver.start()
        print('请移动标定板或车辆，采集多个视角（Ctrl+C 结束采集）...')
        try:
            points_buf = []
            t0 = time.time()
            while len(board_poses) < args.views:
                pkt = receiver.recv_packet()
                if pkt is None:
                    continue
                pts = parse_robosense_msop_simple(pkt)
                if pts:
                    points_buf.extend(pts)
                if time.time() - t0 > 1.0 and len(points_buf) > 500:
                    cloud = np.array(points_buf)
                    points_buf = []
                    t0 = time.time()
                    try:
                        n, d, inliers = fit_plane_ransac(cloud, thresh=0.04)
                        pose = estimate_board_pose(inliers, n, (args.board_w, args.board_h))
                        board_poses.append(pose)
                        print(f'  已采集视角 {len(board_poses)}/{args.views}')
                    except Exception as e:
                        print(f'  检测失败: {e}')
        except KeyboardInterrupt:
            print('\n采集结束')
        finally:
            receiver.stop()

    if len(board_poses) < 2:
        print('[ERROR] 有效视角不足，无法标定')
        return

    print(f'\n开始多视角外参优化（共 {len(board_poses)} 视角）...')
    result = calibrate_extrinsic_multi_view(board_poses)

    print('\n' + '=' * 60)
    print('【标定结果】雷达 → 车体/IMU 外参')
    print(f"  平移 (m):  X={result['translation']['x']:.4f}  Y={result['translation']['y']:.4f}  Z={result['translation']['z']:.4f}")
    print(f"  欧拉角 (deg): yaw={result['euler_deg']['yaw']:.3f}  pitch={result['euler_deg']['pitch']:.3f}  roll={result['euler_deg']['roll']:.3f}")
    print(f"  代价: {result['cost']:.6f}")
    print('=' * 60)

    print('\n可写入 lidar_localization_hardware.cfg 的建议值：')
    print(f"  flidar2imu_X     = {result['translation']['x']:.6f};")
    print(f"  flidar2imu_Y     = {result['translation']['y']:.6f};")
    print(f"  flidar2imu_angle = {np.deg2rad(result['euler_deg']['yaw']):.6f};  # rad")

    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    report = {
        'translation': result['translation'],
        'euler_deg': result['euler_deg'],
        'cost': result['cost'],
        'n_views': result['n_views'],
        'R': result['R'].tolist(),
        't': result['t'].tolist(),
    }
    report_path = out_dir / 'lidar_pose_calib_result.json'
    report_path.write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding='utf-8')
    print(f'\n结果已保存: {report_path}')
    print('\n下一步建议：')
    print('  1. 把 flidar2imu_* 写入硬件 cfg')
    print('  2. 同步检查 fLidarRMatrix')
    print('  3. 用检查清单验证横向误差 / fitness')
    print('  4. 真实雷达时完善 parse_robosense_msop_simple()')


def main():
    parser = argparse.ArgumentParser(description='雷达UDP + 张正友思想位置标定')
    parser.add_argument('--port', type=int, default=2412)
    parser.add_argument('--bind', default='0.0.0.0')
    parser.add_argument('--demo', action='store_true')
    parser.add_argument('--views', type=int, default=5)
    parser.add_argument('--board-w', type=float, default=1.0)
    parser.add_argument('--board-h', type=float, default=0.8)
    parser.add_argument('--out-dir', default='')
    args = parser.parse_args()
    if not args.out_dir:
        args.out_dir = str(Path(__file__).resolve().parent)
    run_calibration(args)


if __name__ == '__main__':
    main()
