import json, pathlib, base64, zlib
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

j = json.load(open("report.json"))
data = np.load("samples.npz")
o = data["odom"]
p = data["cloud"]
r = Rotation.from_quat(o[:, 5:9])
up = r.apply(np.array(j["mean_accel"])).mean(axis=0)
up /= np.linalg.norm(up)
y = np.cross(up, [1, 0, 0])
y /= np.linalg.norm(y)
basis = np.array([np.cross(y, up), y, up])
p = p @ basis.T
pos = (o[:, 2:5] - o[0, 2:5]) @ basis.T * 1000
dist = np.linalg.norm(pos, axis=1)
angle = np.degrees((r[0].inv() * r).magnitude())
xy = np.linalg.norm(pos[:, :2], axis=1)
t = o[:, 0] - o[0, 0]


def near(q):
    return (
        np.isfinite(q).all(axis=1)
        & (np.linalg.norm(q, axis=1) > 0.25)
        & (np.linalg.norm(q, axis=1) < 10)
    )


a = p[: data["counts"][:50].sum()]
b = p[-data["counts"][-50:].sum() :]
a = a[near(a)]
b = b[near(b)]


def dists(x, y):
    return cKDTree(x).query(y, workers=6)[0] * 1000


ds = np.r_[dists(a, b), dists(b, a)]
j.update(
    elapsed=t[-1],
    world_to_view=basis.tolist(),
    total_points=len(p),
    end_mm=dist[-1],
    end_xyz_mm=pos[-1].tolist(),
    max_mm=dist.max(),
    p95_mm=np.percentile(dist, 95),
    end_xy_mm=xy[-1],
    max_xy_mm=xy.max(),
    end_angle_deg=angle[-1],
    max_angle_deg=angle.max(),
    nn_p50_mm=np.median(ds),
    nn_p95_mm=np.percentile(ds, 95),
    nn_within_50mm=float(np.mean(ds <= 50)),
    nn_n=len(ds),
)
q = p[near(p)]
vox, ct = np.unique(np.floor(q / 0.05).astype(np.int16), axis=0, return_counts=True)
vox = vox[ct >= 2]
j.update(plotted_voxels=len(vox), voxel_m=0.05, near_counts=len(q))
print({k: v for k, v in j.items() if k not in ("topics", "imu", "registered", "odom")})
s = (
    json.dumps(j).encode()
    + b"\n###\n"
    + np.c_[t, pos, dist, angle].astype("<f4").tobytes()
    + vox.astype("<i2").tobytes()
)
pack = base64.b64encode(zlib.compress(s, 9))
print(len(pack))
open("view.b64", "xb").write(pack)
