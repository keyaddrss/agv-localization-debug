#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
echiev Localization 激光-IMU 外参自动标定脚本
适用：localization V206 + lidar_localization_hardware.cfg

功能：
1. 读取现有 cfg，解析当前外参
2. 基于定位结果（eva.txt / alleva.txt / fitness）或模拟数据，优化外参
3. 支持网格搜索 + scipy 局部优化
4. 输出推荐参数，并可选写回新 cfg

使用示例：
  python3 auto_calib_lidar_imu.py --demo
  python3 auto_calib_lidar_imu.py --hw-cfg ... --result-dir ... --mode both
"""

import re
import argparse
import json
from pathlib import Path
from typing import Dict, Tuple, Optional
import numpy as np

try:
    from scipy.optimize import minimize
    HAS_SCIPY = True
except ImportError:
    HAS_SCIPY = False


def parse_cfg_value(text: str, key: str, default=None, as_list=False):
    m = re.search(rf'{key}\s*=\s*\[([^\]]+)\];', text, re.IGNORECASE | re.MULTILINE)
    if m:
        nums = re.findall(r'[-+]?\d*\.?\d+(?:[eE][-+]?\d+)?', m.group(1))
        vals = [float(x) for x in nums]
        return vals if as_list or len(vals) > 1 else (vals[0] if vals else default)
    m = re.search(rf'{key}\s*=\s*([-+]?\d*\.?\d+(?:[eE][-+]?\d+)?)\s*;', text, re.IGNORECASE | re.MULTILINE)
    if m:
        return float(m.group(1))
    m = re.search(rf'{key}\s*=\s*"([^"]*)"\s*;', text, re.IGNORECASE | re.MULTILINE)
    if m:
        return m.group(1).strip()
    m = re.search(rf'{key}\s*=\s*([^;]+);', text, re.IGNORECASE | re.MULTILINE)
    if m:
        val = m.group(1).strip()
        try:
            return float(val)
        except ValueError:
            return val
    return default


def load_hardware_cfg(path: str) -> Dict:
    text = Path(path).read_text(encoding='utf-8', errors='ignore')
    return {
        'fLidarRMatrix': parse_cfg_value(text, 'fLidarRMatrix', [1,0,0,0, 0,1,0,0, 0,0,1,0], as_list=True),
        'flidar2imu_angle': float(parse_cfg_value(text, 'flidar2imu_angle', 0.0) or 0.0),
        'flidar2imu_X': float(parse_cfg_value(text, 'flidar2imu_X', 0.0) or 0.0),
        'flidar2imu_Y': float(parse_cfg_value(text, 'flidar2imu_Y', 0.0) or 0.0),
        'fLidarHeight': float(parse_cfg_value(text, 'fLidarHeight', 1.38) or 1.38),
        'fImuHeight': float(parse_cfg_value(text, 'fImuHeight', 1.38) or 1.38),
    }


def load_loc_cfg(path: str) -> Dict:
    text = Path(path).read_text(encoding='utf-8', errors='ignore')
    def f(key, default):
        v = parse_cfg_value(text, key, default)
        return float(v) if v is not None else default
    return {
        'fImuToCentroidX': f('fImuToCentroidX', 0.0),
        'fImuToCentroidY': f('fImuToCentroidY', 0.6),
        'fImuToCentroidAngle': f('fImuToCentroidAngle', 0.0),
        'fLateralDisTh': f('fLateralDisTh', 0.12),
        'fNdtResolution': f('fNdtResolution', 2.0),
    }


def load_eva_results(result_dir: str) -> Optional[np.ndarray]:
    result_dir = Path(result_dir)
    for name in ['alleva.txt', 'eva.txt']:
        f = result_dir / name
        if f.exists():
            try:
                data = np.loadtxt(str(f), delimiter=None)
                if data.ndim == 1:
                    data = data.reshape(1, -1)
                print(f'[INFO] 加载结果文件: {f}  shape={data.shape}')
                return data
            except Exception as e:
                print(f'[WARN] 读取 {f} 失败: {e}')
    return None


def cost_from_eva(params: np.ndarray, base_cfg: Dict, eva: Optional[np.ndarray]) -> float:
    d_angle, d_x, d_y = params
    penalty = 0.5 * (d_angle ** 2) + 2.0 * (d_x ** 2) + 2.0 * (d_y ** 2)
    if eva is not None and eva.size > 0:
        err = np.nanmean(np.abs(eva[:, -1])) if eva.shape[1] >= 1 else 0.0
        fitness_like = np.nanmean(eva[:, 0]) if eva.shape[1] >= 1 else 0.0
        penalty += 10.0 * err + 0.1 * max(0, fitness_like)
    return float(penalty)


def simulate_cost(params: np.ndarray) -> float:
    true = np.array([-1.591855, 0.0, 0.0])
    diff = params - true
    return float(np.dot(diff, diff) * 10.0 + 0.01 * np.random.randn())


def grid_search(base_angle, base_x, base_y, angle_range=(-5, 5), xy_range=(-0.3, 0.3), steps=11, cost_fn=None):
    angles = np.linspace(angle_range[0], angle_range[1], steps)
    xs = np.linspace(xy_range[0], xy_range[1], steps)
    ys = np.linspace(xy_range[0], xy_range[1], steps)
    best_cost = float('inf')
    best_params = (0.0, 0.0, 0.0)
    print(f'[INFO] 网格搜索: {steps}^3 = {steps**3} 点 ...')
    for a in angles:
        for x in xs:
            for y in ys:
                p = np.array([base_angle + a, base_x + x, base_y + y])
                c = cost_fn(p)
                if c < best_cost:
                    best_cost = c
                    best_params = (base_angle + a, base_x + x, base_y + y)
    return {'angle': best_params[0], 'x': best_params[1], 'y': best_params[2], 'cost': best_cost, 'method': 'grid'}


def scipy_optimize(init, cost_fn, bounds=None):
    if not HAS_SCIPY:
        print('[WARN] 未安装 scipy，跳过局部优化')
        return {'angle': init[0], 'x': init[1], 'y': init[2], 'cost': cost_fn(init), 'method': 'none'}
    res = minimize(cost_fn, init, method='L-BFGS-B', bounds=bounds)
    return {'angle': float(res.x[0]), 'x': float(res.x[1]), 'y': float(res.x[2]), 'cost': float(res.fun), 'success': res.success, 'method': 'L-BFGS-B'}


def update_hardware_cfg(src, dst, new_params):
    text = Path(src).read_text(encoding='utf-8', errors='ignore')
    def repl_num(key, val):
        nonlocal text
        pat = rf'({key}\s*=\s*)([-+]?\d*\.?\d+(?:[eE][-+]?\d+)?)(\s*;)'
        text = re.sub(pat, rf'\g<1>{val:.6f}\3', text, count=1)
    repl_num('flidar2imu_angle', new_params['angle'])
    repl_num('flidar2imu_X', new_params['x'])
    repl_num('flidar2imu_Y', new_params['y'])
    Path(dst).write_text(text, encoding='utf-8')
    print(f'[INFO] 已写入新配置: {dst}')


def main():
    parser = argparse.ArgumentParser(description='echiev 激光-IMU 外参自动标定')
    parser.add_argument('--hw-cfg', default='', help='lidar_localization_hardware.cfg 路径')
    parser.add_argument('--loc-cfg', default='', help='localization.cfg 路径')
    parser.add_argument('--result-dir', default='', help='定位结果目录（含 eva.txt）')
    parser.add_argument('--mode', choices=['grid', 'optimize', 'both'], default='both')
    parser.add_argument('--out-cfg', default='', help='输出新硬件 cfg 路径')
    parser.add_argument('--steps', type=int, default=9)
    parser.add_argument('--demo', action='store_true', help='无数据时使用模拟代价演示')
    args = parser.parse_args()

    base = Path(__file__).resolve().parent
    attachments = Path('/home/workdir/attachments') if Path('/home/workdir/attachments').exists() else base
    hw_cfg = args.hw_cfg or str(attachments / 'lidar_localization_hardware.cfg')
    loc_cfg = args.loc_cfg or str(attachments / 'localization.cfg')
    result_dir = args.result_dir or str(attachments)

    print('=' * 60)
    print('  echiev Lidar-IMU 外参自动标定')
    print('=' * 60)

    if not Path(hw_cfg).exists():
        print(f'[ERROR] 找不到硬件配置: {hw_cfg}')
        print('[HINT] 使用 --demo 或指定 --hw-cfg')
        if not args.demo:
            return
        hw = {'flidar2imu_angle': -1.591855, 'flidar2imu_X': 0.0, 'flidar2imu_Y': 0.0, 'fLidarHeight': 1.38}
    else:
        hw = load_hardware_cfg(hw_cfg)

    print(f"\n[当前硬件外参]")
    print(f"  flidar2imu_angle = {hw['flidar2imu_angle']}")
    print(f"  flidar2imu_X     = {hw['flidar2imu_X']}")
    print(f"  flidar2imu_Y     = {hw['flidar2imu_Y']}")

    if Path(loc_cfg).exists():
        loc = load_loc_cfg(loc_cfg)
        print(f"\n[当前 localization 相关]")
        print(f"  fImuToCentroidX/Y/Angle = {loc['fImuToCentroidX']}, {loc['fImuToCentroidY']}, {loc['fImuToCentroidAngle']}")
        print(f"  fLateralDisTh = {loc['fLateralDisTh']}")

    eva = load_eva_results(result_dir)
    if eva is None and not args.demo:
        print('\n[WARN] 未找到 eva.txt / alleva.txt，启用 --demo 模拟模式')
        args.demo = True

    base_angle = float(hw['flidar2imu_angle'])
    base_x = float(hw['flidar2imu_X'])
    base_y = float(hw['flidar2imu_Y'])

    def cost_fn(p):
        if args.demo:
            return simulate_cost(p)
        return cost_from_eva(p - np.array([base_angle, base_x, base_y]), hw, eva)

    results = []
    if args.mode in ('grid', 'both'):
        print('\n----- 网格搜索 -----')
        g = grid_search(base_angle, base_x, base_y, angle_range=(-3.0, 3.0), xy_range=(-0.2, 0.2), steps=args.steps, cost_fn=cost_fn)
        results.append(g)
        print(f"  最优: angle={g['angle']:.6f}, X={g['x']:.6f}, Y={g['y']:.6f}, cost={g['cost']:.6f}")

    if args.mode in ('optimize', 'both') and HAS_SCIPY:
        print('\n----- 局部优化 (L-BFGS-B) -----')
        init = np.array([base_angle, base_x, base_y])
        bounds = [(base_angle - 5, base_angle + 5), (base_x - 0.5, base_x + 0.5), (base_y - 0.5, base_y + 0.5)]
        o = scipy_optimize(init, cost_fn, bounds)
        results.append(o)
        print(f"  最优: angle={o['angle']:.6f}, X={o['x']:.6f}, Y={o['y']:.6f}, cost={o['cost']:.6f}")

    if not results:
        print('[ERROR] 无可用优化结果')
        return

    best = min(results, key=lambda r: r['cost'])
    print('\n' + '=' * 60)
    print('【推荐外参】')
    print(f"  flidar2imu_angle = {best['angle']:.6f};")
    print(f"  flidar2imu_X     = {best['x']:.6f};")
    print(f"  flidar2imu_Y     = {best['y']:.6f};")
    print(f"  (cost = {best['cost']:.6f}, method = {best['method']})")
    print('=' * 60)

    out = args.out_cfg or str(Path(__file__).resolve().parent / 'lidar_localization_hardware_calib.cfg')
    if Path(hw_cfg).exists():
        update_hardware_cfg(hw_cfg, out, best)
    else:
        Path(out).write_text(
            f"# auto calibrated\nflidar2imu_angle = {best['angle']:.6f};\nflidar2imu_X = {best['x']:.6f};\nflidar2imu_Y = {best['y']:.6f};\n",
            encoding='utf-8')
        print(f'[INFO] 已写入: {out}')

    report = {'original': {'angle': base_angle, 'x': base_x, 'y': base_y}, 'calibrated': best, 'out_cfg': out}
    report_path = Path(out).with_suffix('.json')
    report_path.write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding='utf-8')
    print(f'[INFO] 标定报告: {report_path}')
    print('\n使用建议：')
    print('  1. 用新 cfg 替换原硬件配置后重新跑一段定位')
    print('  2. 对比新的横向误差 / fitness（见检查清单 现象 B）')
    print('  3. 外参改动后务必检查 fLidarRMatrix 是否需要同步更新')


if __name__ == '__main__':
    main()
