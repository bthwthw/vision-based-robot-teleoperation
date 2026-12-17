"""Receive-only RC/VC feedback verification; never sends EGM references.

Run from root: python -m RobotStudio.test_egm_feedback --help
Use EGM Position Stream, NOT EGMRunPose.
"""
import argparse
import socket
import time
import numpy as np
from scipy.spatial.transform import Rotation
from google.protobuf.message import DecodeError

from src import egm_pb2
from tools.design_velocity_region import fk_jac, TOOL_NAME


def decode(data):
    msg = egm_pb2.EgmRobot()
    msg.ParseFromString(data)
    fb = msg.feedBack
    q = np.asarray(fb.joints.joints, dtype=float)
    p = np.array([fb.cartesian.pos.x, fb.cartesian.pos.y, fb.cartesian.pos.z])
    ori = fb.cartesian.orient
    quat = np.array([ori.u0, ori.u1, ori.u2, ori.u3])
    if (not msg.header.HasField('tm') or not msg.header.HasField('seqno')
            or not fb.HasField('cartesian') or not fb.cartesian.HasField('pos')
            or not fb.cartesian.HasField('orient') or q.shape != (6,)
            or not np.isfinite(np.r_[q, p, quat]).all()
            or abs(np.linalg.norm(quat)-1.) > .01):
        raise ValueError('Incomplete or invalid EGM feedback')
    expected, r, _ = fk_jac(np.deg2rad(q))
    err_mm = np.linalg.norm(p-expected*1000)
    err_deg = np.degrees((Rotation.from_matrix(r).inv()*Rotation.from_quat(quat[[1,2,3,0]])).magnitude())
    return msg.header.seqno, msg.header.tm, q, p, quat, err_mm, err_deg


def timing_consistent(intervals, steps, expected_ms):
    # Header timestamps are integer milliseconds. Permit a one-ms variation
    # around nominal, but not dropped/duplicate packets or a shifted median.
    return (np.all(steps == 1) and np.median(intervals) == expected_ms
            and np.all(intervals > 0) and np.all(np.abs(intervals-expected_ms) <= 1))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--bind', default='127.0.0.1')
    parser.add_argument('--peer', default='127.0.0.1')
    parser.add_argument('--port', type=int, default=6510)
    parser.add_argument('--samples', type=int, default=200)
    parser.add_argument('--expected-ms', type=int, default=16)
    parser.add_argument('--timeout', type=float, default=15.)
    args = parser.parse_args()
    if args.samples < 2 or args.expected_ms <= 0 or args.timeout <= 0:
        parser.error('samples >= 2, positive expected-ms and timeout required')
    rows = []
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.bind((args.bind, args.port))
        sock.settimeout(.5)
        print(f'RECEIVE ONLY | {args.bind}:{args.port} <- {args.peer} | model {TOOL_NAME}', flush=True)
        end = time.monotonic()+args.timeout
        while len(rows) < args.samples and time.monotonic() < end:
            try:
                data, addr = sock.recvfrom(4096)
            except socket.timeout:
                continue
            if addr[0] != args.peer:
                continue
            try:
                rows.append(decode(data))
            except (ValueError, DecodeError):
                continue
    if len(rows) < args.samples:
        print(f'INCOMPLETE: {len(rows)}/{args.samples} valid samples; check stream/tool/network.')
        return 1
    seq = [r[0] for r in rows]
    tm = [r[1] for r in rows]
    intervals = np.diff(tm) % 2**32
    steps = np.diff(seq) % 2**32
    _, _, q, p, quat, _, _ = rows[-1]
    err_mm = max(r[5] for r in rows)
    err_deg = max(r[6] for r in rows)
    print('Joints (deg):', q.round(5).tolist())
    print('TCP (mm):', p.round(5).tolist())
    print('Quaternion (wxyz):', quat.round(7).tolist())
    print(f'FK discrepancies max: {err_mm:.4f} mm / {err_deg:.4f} deg')
    print(f'Controller interval median: {np.median(intervals):.1f} ms; non-unit sequence steps: {np.count_nonzero(steps!=1)}')
    values, counts = np.unique(intervals, return_counts=True)
    print('Controller interval histogram (ms: count):', dict(zip(values.tolist(), counts.tolist())))
    model_ok = err_mm <= 2. and err_deg <= 1.
    timing_ok = timing_consistent(intervals, steps, args.expected_ms)
    print(f'Model: {"PASS" if model_ok else "FAIL"}; timing (nominal +/- 1 ms): {"PASS" if timing_ok else "FAIL"}')
    passed = model_ok and timing_ok
    print('PASS feedback/model consistency (NOT motion approval)' if passed else 'FAIL feedback/model/timing consistency')
    return 0 if passed else 1


if __name__ == '__main__':
    raise SystemExit(main())
