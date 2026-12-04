"""Estimate the camera mount rotation from a Bumi bag and check it.

The recorded `/ubuntu/camera/rgbd/body_mount` is a pure axis swap: its camera
pitch is uncalibrated, which tilts every depth cloud ~10 deg in the body frame
and curls the mapping floor into arcs.

This measures the mount from data instead of guessing:

  * take frames while the body IMU says the robot is still (the start of each
    bag has 10-30 s of standing);
  * unproject the depth frame and fit the floor plane (robust trimmed SVD);
  * the floor normal in camera coordinates is "up"; the IMU quaternion gives
    "up" in body coordinates, so the camera->body rotation is fixed by the two;
  * average over frames and report the correction against the recorded mount.

Run it on several bags: independent recordings that agree are the evidence
that the estimate is a mount property and not a per-session fluke.

    . perception/sim/env.sh
    python3 perception/sim/calibrate_mount.py --bag ~/data/bumi/bag \
        [--bag ~/data/bumi/bag-main] --out ~/data/bumi/mount.json
"""
import argparse
import json
import sqlite3
import sys
import zlib
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

DEPTH = '/ubuntu/camera/depth'
BODY_IMU = '/ubuntu/state/imu'
MOUNT = '/ubuntu/camera/rgbd/body_mount'
INFO = '/ubuntu/odometry_input/info'


def rotation(q):
    x, y, z, w = np.asarray(q, float) / np.linalg.norm(q)
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


def rows(bag, topic):
    out = []
    for path in sorted(Path(bag).glob('*.db3')):
        con = sqlite3.connect(f'file:{path}?mode=ro', uri=True)
        try:
            row = con.execute('SELECT id FROM topics WHERE name=?', (topic,)).fetchone()
            if row:
                out += con.execute('SELECT timestamp, data FROM messages WHERE topic_id=?', (row[0],)).fetchall()
        finally:
            con.close()
    out.sort()
    return out


def first_json(bag, topic):
    from rclpy.serialization import deserialize_message
    from std_msgs.msg import String
    data = rows(bag, topic)
    return json.loads(deserialize_message(data[0][1], String).data) if data else None


def still_intervals(imu, window_s=1.0, gyro_max=.1, accel_std_max=.15):
    t = np.array([v['stamp_ns'] for v in imu]) / 1e9
    gyro = np.array([v['angular_vel'] for v in imu])
    accel = np.array([v['linear_acc'] for v in imu])
    good = []
    for i in range(len(t)):
        j = np.searchsorted(t, t[i] + window_s)
        if j >= len(t):
            break
        if np.linalg.norm(gyro[i:j], axis=1).max() < gyro_max and accel[i:j].std(0).max() < accel_std_max:
            good.append(i)
    return good


def floor_up_in_camera(depth_packet, K, K_shape, stride=4, min_range=.4, max_range=3.5):
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import CompressedImage
    msg = deserialize_message(depth_packet, CompressedImage)
    raw = zlib.decompress(bytes(msg.data))
    h, w = (int(v) for v in K_shape)
    if len(raw) != h * w * 2:
        return None
    depth = np.frombuffer(raw, '<u2')
    d = depth.reshape(h, w).astype(np.float32) * .001
    vs, us = np.mgrid[0:h:stride, 0:w:stride]
    z = d[vs, us]
    x = (us - K[0, 2]) * z / K[0, 0]
    y = (vs - K[1, 2]) * z / K[1, 1]
    pts = np.stack([x, y, z], -1).reshape(-1, 3)
    # Floor below the camera, ahead, inside a bounded patch.
    keep = (pts[:, 1] > .1) & (pts[:, 2] > min_range) & (pts[:, 2] < max_range) & (np.abs(pts[:, 0]) < 1.5)
    pts = pts[keep]
    if len(pts) < 200:
        return None
    for _ in range(3):
        c = pts - pts.mean(0)
        n = np.linalg.svd(c, full_matrices=False)[2][-1]
        r = c @ n - np.median(c @ n)
        pts = pts[np.abs(r) < max(.03, 2*np.percentile(np.abs(r), 60))]
        if len(pts) < 200:
            return None
    n = n / np.linalg.norm(n)
    if n[1] > 0:          # optical y points down; "up" is -y
        n = -n
    residual = np.percentile(np.abs((pts - pts.mean(0)) @ n), 95)
    return n, len(pts), residual


def min_rotation(a, b):
    a, b = a/np.linalg.norm(a), b/np.linalg.norm(b)
    v = np.cross(a, b)
    c = float(a @ b)
    if np.linalg.norm(v) < 1e-9:
        return np.eye(3)
    vx = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    return np.eye(3) + vx + vx @ vx * (1 / (1 + c))


def calibrate(bag):
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import CameraInfo
    from std_msgs.msg import String
    imu = [json.loads(deserialize_message(raw, String).data) for _, raw in rows(bag, BODY_IMU)]
    if not imu:
        raise SystemExit(f'{bag}: no body IMU')
    info = deserialize_message(rows(bag, INFO)[0][1], CameraInfo)
    K = np.asarray(info.k).reshape(3, 3)
    shape = (int(info.height), int(info.width))
    declared = np.asarray(first_json(bag, MOUNT)['matrix'], float)[:3, :3]
    depth = rows(bag, DEPTH)
    stamps = np.array([t for t, _ in depth]) / 1e9
    imu_t = np.array([v['stamp_ns'] for v in imu]) / 1e9
    results = []
    for i in still_intervals(imu)[::10]:           # one frame every ~0.6 s of standing
        t0 = imu_t[i]
        j = int(np.searchsorted(stamps, t0))
        if j >= len(depth) or abs(stamps[j] - t0) > .1:
            continue
        fit = floor_up_in_camera(depth[j][1], K, shape)
        if fit is None:
            continue
        up_cam, count, residual = fit
        body_up = rotation(imu[i]['quaternion']).T @ np.array([0., 0., 1.])
        predicted = declared @ up_cam                 # where the recorded mount puts it
        correction = min_rotation(predicted, body_up)  # rotation in the body frame
        results.append((correction, count, residual))
    if not results:
        raise SystemExit(f'{bag}: no still depth frame with a usable floor')
    # Mean correction via rotation averaging (small angles: project to so(3)).
    so3 = np.array([np.array([r[2, 1]-r[1, 2], r[0, 2]-r[2, 0], r[1, 0]-r[0, 1]]) / 2.
                    for r, _, _ in results])
    v = so3.mean(0)
    seed = results[0][0]
    # rebuild a mean rotation from the mean axis-angle
    angle = np.linalg.norm(v)
    if angle < 1e-9:
        mean = np.eye(3)
    else:
        k = v / angle
        kx = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
        mean = np.eye(3) + np.sin(angle) * kx + (1 - np.cos(angle)) * kx @ kx
    corrected = rigid4(mean @ declared)
    return dict(bag=str(bag), frames=len(results), declared=rigid4(declared).tolist(),
                correction=rigid4(mean).tolist(), corrected=corrected.tolist(),
                correction_deg=float(np.degrees(np.linalg.norm(v))),
                floor_residual_m=float(np.median([r for _, _, r in results])),
                frames_used=len(results), seed=np.round(seed, 3).tolist())


def rigid4(rotation3):
    m = np.eye(4)
    m[:3, :3] = rotation3
    return m


def describe(matrix, declared):
    rel = np.linalg.inv(np.asarray(declared)[:3, :3]) @ np.asarray(matrix)[:3, :3]
    pitch = np.degrees(np.arctan2(-rel[2, 0], np.hypot(rel[2, 1], rel[2, 2])))
    yaw = np.degrees(np.arctan2(rel[1, 0], rel[0, 0]))
    roll = np.degrees(np.arctan2(rel[2, 1], rel[2, 2]))
    return f'roll {roll:+.2f} deg, pitch {pitch:+.2f} deg, yaw {yaw:+.2f} deg'


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--bag', action='append', required=True)
    parser.add_argument('--out')
    args = parser.parse_args(argv)
    reports = []
    for bag in args.bag:
        r = calibrate(Path(bag).expanduser())
        reports.append(r)
        print(f"{Path(bag).name}: {r['frames']} still frames, floor residual {r['floor_residual_m']:.3f} m, "
              f"correction {r['correction_deg']:.2f} deg ({describe(np.asarray(r['correction']), np.asarray(r['declared']))})")
    if len(reports) > 1:
        mats = [np.asarray(r['corrected']) for r in reports]
        pairs = [describe(mats[i], np.asarray(reports[0]['declared'])) for i in range(len(mats))]
        for p, r in zip(pairs, reports):
            print(f"  corrected mount from {Path(r['bag']).name}: {p}")
        d = [np.degrees(np.arccos(np.clip((np.trace(mats[0][:3, :3].T @ m[:3, :3]) - 1) / 2, -1, 1))) for m in mats[1:]]
        print(f"  agreement between bags: up to {max(d):.2f} deg apart")
    if args.out:
        out = Path(args.out).expanduser()
        payload = dict(declared=reports[0]['declared'], corrected=reports[0]['corrected'],
                       per_bag=[dict(bag=r['bag'], corrected=r['corrected'], frames=r['frames']) for r in reports])
        out.write_text(json.dumps(payload, indent=1))
        print('written', out)


if __name__ == '__main__':
    main()
