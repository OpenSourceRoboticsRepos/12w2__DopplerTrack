#!/usr/bin/env python3
"""Synthetic FMCW-LiDAR sequence for the DopplerTrack demo.

The authors' datasets are only available on request (Google Form), so this
script ray-casts a small road scene and writes it in the same layout the repo
expects:

  <out>/data/original_bin/<name>/NNNNNN.bin   float32 x,y,z,intensity,velocity,time (Aq format)
  <out>/data/dynamic_pcd/<name>/NNN.pcd       points of moving objects (used by the point-IoU eval)
  <out>/eval/groundtruth/<name>.txt           frame,id,x,y,length,width,1,class,yaw,-1 (sensor frame)

Scene (sensor frame: x forward, y left, z up, sensor 1.75 m above ground):
  ego vehicle driving +x at 5 m/s, ground plane, two building facades and poles
  (all static), plus 4 moving objects: an oncoming car, a faster car in the
  right lane, a cyclist and a pedestrian walking diagonally.
Doppler (radial) velocity of each return = (v_obj - v_ego) . ray_direction.
"""
import argparse
import os
import numpy as np

DT = 0.1
EGO_V = 5.0
SENSOR_H = 1.75
WALL_Y = 12.0
MAX_R = 100.0

# id, class, (x0 relative to ego at t=0, y0), (vx, vy) world, (length, width, height)
OBJECTS = [
    (1, 3, (75.0, 3.5), (-8.0, 0.0), (4.5, 1.9, 1.5)),    # oncoming car
    (2, 3, (12.0, -3.5), (9.0, 0.0), (4.6, 1.9, 1.6)),    # faster car, right lane
    (3, 2, (20.0, -7.0), (2.5, 0.0), (1.8, 0.6, 1.7)),    # cyclist
    (4, 1, (22.0, 8.0), (-1.5, -1.2), (0.6, 0.6, 1.7)),   # pedestrian, diagonal
]


def ray_dirs():
    az = np.deg2rad(np.arange(-60.0, 60.0 + 1e-6, 0.2))
    el = np.deg2rad(np.arange(-20.0, 5.0 + 1e-6, 0.4))
    A, E = np.meshgrid(az, el)
    d = np.stack([np.cos(E) * np.cos(A), np.cos(E) * np.sin(A), np.sin(E)], -1)
    return d.reshape(-1, 3)


def box_hit(d, c, yaw, size):
    """Ray (origin 0, dirs d) vs. oriented box (center c, yaw, l/w/h). Returns t (inf if miss)."""
    cy, sy = np.cos(-yaw), np.sin(-yaw)
    o = -np.asarray(c, float)
    o = np.array([cy * o[0] - sy * o[1], sy * o[0] + cy * o[1], o[2]])
    dl = np.stack([cy * d[:, 0] - sy * d[:, 1], sy * d[:, 0] + cy * d[:, 1], d[:, 2]], -1)
    half = np.asarray(size, float) / 2
    with np.errstate(divide="ignore", invalid="ignore"):
        t1 = (-half - o) / dl
        t2 = (half - o) / dl
    tmin = np.nanmax(np.minimum(t1, t2), axis=1)
    tmax = np.nanmin(np.maximum(t1, t2), axis=1)
    hit = (tmax >= tmin) & (tmin > 0)
    return np.where(hit, tmin, np.inf)


def write_pcd(path, pts):
    with open(path, "w") as f:
        f.write("# .PCD v0.7\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
                f"WIDTH {len(pts)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(pts)}\nDATA ascii\n")
        for p in pts:
            f.write(f"{p[0]:.4f} {p[1]:.4f} {p[2]:.4f}\n")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--name", default="Synthetic")
    ap.add_argument("--frames", type=int, default=60)
    ap.add_argument("--min-gt-points", type=int, default=15)
    ap.add_argument("--seed", type=int, default=0)
    a = ap.parse_args()
    rng = np.random.default_rng(a.seed)

    bin_dir = os.path.join(a.out, "data", "original_bin", a.name)
    pcd_dir = os.path.join(a.out, "data", "dynamic_pcd", a.name)
    gt_dir = os.path.join(a.out, "eval", "groundtruth")
    for p in (bin_dir, pcd_dir, gt_dir):
        os.makedirs(p, exist_ok=True)

    d = ray_dirs()
    n = len(d)
    gt_lines = []
    poles_x = np.arange(5.0, 200.0, 15.0)  # world x of static poles at y=+-9

    for k in range(a.frames):
        t = k * DT
        ego_x = EGO_V * t
        best = np.full(n, np.inf)
        label = np.zeros(n, int)          # 0 static, >0 object id
        vel = np.zeros((n, 3))            # world velocity of hit surface

        # ground plane
        with np.errstate(divide="ignore"):
            tg = np.where(d[:, 2] < 0, -SENSOR_H / d[:, 2], np.inf)
        best = np.minimum(best, tg)
        # facades y = +-WALL_Y
        with np.errstate(divide="ignore"):
            tw = np.where(d[:, 1] > 0, WALL_Y / d[:, 1], np.where(d[:, 1] < 0, -WALL_Y / d[:, 1], np.inf))
        best = np.minimum(best, tw)
        # poles (static boxes 0.3 x 0.3 x 4 m)
        for px in poles_x:
            rx = px - ego_x
            if rx < 1 or rx > MAX_R:
                continue
            for py in (9.0, -9.0):
                th = box_hit(d, (rx, py, -SENSOR_H + 2.0), 0.0, (0.3, 0.3, 4.0))
                m = th < best
                best[m] = th[m]
                label[m] = 0
                vel[m] = 0
        # moving objects
        poses = {}
        for oid, cls, (x0, y0), (vx, vy), size in OBJECTS:
            cx = x0 + (vx - EGO_V) * t
            cy = y0 + vy * t
            yaw = float(np.arctan2(vy, vx))
            c = (cx, cy, -SENSOR_H + size[2] / 2)
            poses[oid] = (cls, cx, cy, yaw, size)
            th = box_hit(d, c, yaw, size)
            m = th < best
            best[m] = th[m]
            label[m] = oid
            vel[m] = (vx, vy, 0.0)

        valid = best < MAX_R
        r = best[valid] + rng.normal(0, 0.02, valid.sum())
        dd = d[valid]
        pts = dd * r[:, None]
        rel_v = vel[valid] - np.array([EGO_V, 0.0, 0.0])
        doppler = np.sum(rel_v * dd, axis=1) + rng.normal(0, 0.05, valid.sum())
        inten = np.where(label[valid] > 0, 40.0, 10.0) + rng.uniform(0, 5, valid.sum())
        tm = np.zeros(valid.sum())
        arr = np.column_stack([pts, inten, doppler, tm]).astype(np.float32)
        arr.tofile(os.path.join(bin_dir, f"{k:06d}.bin"))

        lab = label[valid]
        dyn = pts[lab > 0]
        frame_id = k + 1  # tracker_node numbers frames from 1
        write_pcd(os.path.join(pcd_dir, f"{frame_id:03}.pcd"), dyn)
        for oid, (cls, cx, cy, yaw, size) in poses.items():
            if np.sum(lab == oid) >= a.min_gt_points:
                gt_lines.append(f"{frame_id},{oid},{cx:.3f},{cy:.3f},{size[0]:.3f},{size[1]:.3f},1,{cls},{yaw:.3f},-1")
        print(f"frame {frame_id:3d}: {len(arr)} pts, dynamic {len(dyn)}, "
              f"visible objs {[oid for oid in poses if np.sum(lab == oid) >= a.min_gt_points]}")

    with open(os.path.join(gt_dir, f"{a.name}.txt"), "w") as f:
        f.write("\n".join(gt_lines) + "\n")
    print(f"[gen] wrote {a.frames} frames, {len(gt_lines)} GT boxes")


if __name__ == "__main__":
    main()
