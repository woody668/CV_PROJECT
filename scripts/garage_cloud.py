#!/usr/bin/env python3
"""从一次 Garage 验收导出按首次观测时间排序的稀疏点云。"""
import argparse
import csv
from pathlib import Path

import numpy as np


POINT = np.dtype([('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('sec', '<f4'), ('robot', 'u1')])


def tracks(folder):
    with (folder/'trajectory.csv').open() as f:
        rows = sorted(csv.DictReader(f), key=lambda row: float(row['sec']))
    return [np.asarray([[float(row[k]) for k in ('sec', 'x', 'y', 'z')]
                        for row in rows if row['robot'] == name])
            for name in ('robot_1', 'robot_2')]


def export(folder, output):
    poses = tracks(folder)
    raw = np.memmap(folder/'scans.f32', dtype='<f4', mode='r').reshape(-1, 3)
    with (folder/'frames.csv').open() as f:
        frames = sorted(csv.DictReader(f), key=lambda row: float(row['sec']))
    # 10 cm 体素保留首个实测点。移除扫描原点和近身回波，保留完整高度。
    seen = set()
    chunks = []
    for row in frames:
        start, count = int(row['offset_points']), int(row['count'])
        robot = int(row['robot'].split('_')[-1])
        t = float(row['sec'])
        track = poses[robot-1]
        origin = np.array([np.interp(t, track[:,0], axis) for axis in track[:,1:3].T])
        xyz = raw[start:start+count]
        xyz = xyz[np.sum((xyz[:,:2]-origin)**2, axis=1) > .55**2]
        x, y, z = np.floor(xyz*10).astype(np.int64).T
        keys, first = np.unique((x << 32) + (y << 16) + z, return_index=True)
        fresh = np.fromiter((key not in seen for key in keys.tolist()), bool, len(keys))
        seen.update(keys[fresh].tolist())
        pts = np.empty(int(fresh.sum()), dtype=POINT)
        pts['x'], pts['y'], pts['z'] = xyz[first[fresh]].T
        pts['sec'], pts['robot'] = t, robot
        chunks.append(pts)
    with output.open('xb') as f:
        header = f"""ply
format binary_little_endian 1.0
comment map coordinates in metres, first observation per 0.10 m voxel
element vertex {len(seen)}
property float x
property float y
property float z
property float sec
property uchar robot
end_header
"""
        f.write(header.encode('ascii'))
        for points in chunks:
            f.write(points.tobytes())
    print(len(frames), 'frames,', len(raw), 'input points,', len(seen), 'exported')


def read_cloud(path):
    with path.open('rb') as f:
        for line in f:
            if line.strip() == b'end_header':
                return np.fromfile(f, dtype=POINT)
    raise ValueError(path)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path, help='包含 scans.f32、frames.csv 和 trajectory.csv 的目录')
    args = parser.parse_args()
    export(args.folder, args.folder/'garage.ply')
