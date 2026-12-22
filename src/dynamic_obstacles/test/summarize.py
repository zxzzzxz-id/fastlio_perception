"""聚合 compare 模式逐帧结果。运动分组来自位姿差分，未标注的候选簇不计作误检。"""
import argparse
import csv
import json

import numpy as np


def summarize(filename):
    with open(filename, encoding='utf-8') as f:
        rows = list(csv.DictReader(f))
    if len(rows) < 3:
        raise ValueError('至少需要三帧有效观测')
    data = {k: np.array([r[k] for r in rows], dtype=np.int64 if k == 'stamp_ns' else float)
            for k in rows[0]}
    stamps = data['stamp_ns']
    if np.any(np.diff(stamps) <= 0):
        raise ValueError('时间不递增，请分段统计')
    t = (stamps - stamps[0]) * 1e-9
    # 约 0.5 秒窗口，减小停驻时位姿抖动对分组的影响。
    i = np.searchsorted(t, t - .25)
    j = np.minimum(np.searchsorted(t, t + .25), len(t) - 1)
    dt = np.maximum(t[j] - t[i], 1e-6)
    speed = np.hypot(data['x'][j] - data['x'][i], data['y'][j] - data['y'][i]) / dt
    yaw = np.unwrap(data['yaw'])
    turn = np.abs(yaw[j] - yaw[i]) / dt
    out = {'frames': len(rows), 'seconds': round(float(t[-1]), 3),
           'dropped_in_node': int(data['dropped'][-1]), 'timing_ms_median_p95': {}}
    for key in ('pre_ms', 'wait_ms', 'a_query_ms', 'linefit_ms', 'b_query_ms',
                'a_ms', 'b_ms', 'wall_ms'):
        out['timing_ms_median_p95'][key] = np.percentile(data[key], [50, 95]).round(4).tolist()
    for key, mask in [('all', t >= 0), ('stationary', (speed < .05) & (turn < .1)),
                      ('straight', (speed > .2) & (turn < .1)), ('turning', turn > .4)]:
        out[key] = {'frames': int(mask.sum())}
        for name in ('a_points', 'b_points', 'a_clusters', 'b_clusters'):
            out[key][name] = int(data[name][mask].sum())
    return out


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('csv')
    print(json.dumps(summarize(parser.parse_args().csv), indent=2))
