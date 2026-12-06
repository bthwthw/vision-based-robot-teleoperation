"""A/B diagnostic for RobotStudio Virtual Controller ONLY.

Constant-X probe remains the ONLY writer to EGM UDP (localhost:6510).
Vision runs in a separate Python interpreter and NEVER sends robot targets.

Run from project root; no source hash pinning. Does not modify any project files.
"""
from __future__ import annotations

import argparse
import hashlib
import importlib.util
import json
import os
import subprocess
import sys
import threading
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
TOOLS = Path(__file__).resolve().parent
PROBE = TOOLS / 'egm_vc_constant_reference_probe.py'
VISION_WRAPPER = TOOLS / 'egm_vc_probe_new_back_forth.py'


def atomic_json(path: Path, payload: dict) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    temp = path.with_name(path.name + '.tmp')
    temp.write_text(json.dumps(payload, indent=2, ensure_ascii=False), encoding='utf-8')
    temp.replace(path)


def sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def validate_project() -> None:
    if Path.cwd().resolve() != ROOT.resolve():
        raise SystemExit('Run from the project ROOT: cd into vision-based-robot-teleoperation first.')
    for path in (PROBE, VISION_WRAPPER, ROOT/'model'/'gesture_recognizer.task'):
        if not path.is_file():
            raise SystemExit(f'Missing required existing project file: {path}')
    # Sanity check only. This is deliberately NOT a fixed hash gate.
    src = PROBE.read_text(encoding='utf-8')
    if not all(token in src for token in ('127.0.0.1', '6510', 'VC ONLY', 'START')):
        raise SystemExit('Constant-X probe no longer has expected localhost/VC confirmations. Review its code before testing.')


def run_child(args: argparse.Namespace) -> int:
    # Reuse EXACT VisionLoad class from the user's single-process B test.
    sys.path.insert(0, str(TOOLS))
    from egm_vc_probe_new_back_forth import VisionLoad

    ready_path = Path(args.ready_file)
    vision_csv = Path(args.vision_csv)
    egm_csv = Path(args.out)
    stop = threading.Event()

    def wait_for_parent() -> None:
        try:
            # Dedicated stdin pipe: STOP command or EOF if parent exits.
            _ = sys.stdin.readline()
        except (EOFError, OSError):
            pass
        stop.set()

    vision = None
    reason = 'RUNNING'
    try:
        vision = VisionLoad(args.playback_file)
        vision.start()
        atomic_json(ready_path, {
            'status': 'READY', 'pid': os.getpid(),
            'vision_csv': str(vision_csv),
            'vision_start_pc_perf_counter_s': vision.started_mono_s,
            'vision_wrapper_sha256': sha256(VISION_WRAPPER),
            'teleop_active': False,
        })
        print('[VISION CHILD] READY pid=', os.getpid(), flush=True)
        threading.Thread(target=wait_for_parent, name='VisionChildStopPipe', daemon=True).start()
        while not stop.wait(0.3):
            if not vision.thread or not vision.thread.is_alive():
                reason = 'VISION_THREAD_EXITED'
                print('[VISION CHILD] Vision thread exited unexpectedly.', flush=True)
                break
            if vision.state and vision.state.worker_errors:
                reason = 'VISION_WORKER_ERRORS'
                print('[VISION CHILD] Worker errors:', vision.state.worker_errors, flush=True)
                break
    except Exception as exc:
        reason = f'VISION_START_ERROR: {type(exc).__name__}: {exc}'
        atomic_json(ready_path, {'status':'ERROR', 'detail':reason, 'pid':os.getpid()})
        print('[VISION CHILD] Error:', reason, flush=True)
        return 3
    finally:
        if vision is not None:
            try:
                vision.stop()
                vision.save(vision_csv, PROBE, egm_csv)
            except Exception as exc:
                print('[VISION CHILD] Failed to save cleanly:', repr(exc), flush=True)
                reason = 'VISION_SAVE_ERROR'
        atomic_json(vision_csv.with_name(vision_csv.stem+'_child_status.json'),
                    {'status':reason, 'pid':os.getpid(), 'finished_wall':time.time()})
    return 0 if reason == 'RUNNING' else 4


def make_args() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description='Split-process Vision-only + Constant-X on RobotStudio VC (no GUI).')
    parser.add_argument('--live-vc', action='store_true', help='Required; physical robots NOT supported')
    parser.add_argument('--speed-mm-s', type=float, default=150.0)
    parser.add_argument('--distance-mm', type=float, default=300.0)
    parser.add_argument('--pairs', type=int, default=3)
    parser.add_argument('--playback-file', default='data/nnew_back forth.db3')
    parser.add_argument('--out', default='', help='Optional EGM CSV output path, under logs/')
    parser.add_argument('--vision-child', action='store_true', help=argparse.SUPPRESS)
    parser.add_argument('--ready-file', default='', help=argparse.SUPPRESS)
    parser.add_argument('--vision-csv', default='', help=argparse.SUPPRESS)
    return parser


def run_parent(args: argparse.Namespace) -> int:
    if not args.live_vc:
        raise SystemExit('Only --live-vc is permitted. No physical robot.')
    validate_project()
    playback = Path(args.playback_file)
    if not playback.is_file() or playback.suffix.lower() not in ('.db3','.bag'):
        raise SystemExit(f'Playback not found: {playback}')
    if not (40 <= args.speed_mm_s <= 200 and 40 <= args.distance_mm <= 300 and 1 <= args.pairs <= 5):
        raise SystemExit('Expected test ranges: 40..200 mm/s, 40..300 mm, pairs 1..5.')
    if args.speed_mm_s != 150 or args.distance_mm != 300 or args.pairs != 3:
        print('[WARNING] You changed baseline parameters; comparison with previous A/B/C is not equivalent.')
    stamp = time.strftime('%Y%m%d_%H%M%S')
    out = Path(args.out or f'logs/VC_CONST_X_SPLIT_VISION_{stamp}.csv')
    if out.exists():
        raise SystemExit(f'Output file already exists (refusing overwrite): {out}')
    out.parent.mkdir(parents=True, exist_ok=True)
    v_csv = out.with_name(out.stem+'_vision_load.csv')
    ready = out.with_name(out.stem+'_vision_ready.json')
    console = out.with_name(out.stem+'_vision_console.txt')
    summary = out.with_name(out.stem+'_split_summary.json')

    print('=== VC A/B TEST: SAME CONSTANT-X + VISION IN SEPARATE PROCESSES ===')
    print('EGM: original probe on main Python process. Vision: separate Python interpreter.')
    print('No camera poses connected to robot; no GUI, no RWS; no fixed SHA256 gate.')
    print('Original probe SHA256 (metadata only):', sha256(PROBE))
    print('Current wrapper SHA256 (metadata only):', sha256(VISION_WRAPPER))
    print('Check loopback 127.0.0.1, original probe safety gates, 300 mm X clearance.')
    print('Run with RobotStudio VIRTUAL CONTROLLER ONLY. Stop main.py first.')
    if input('Type exactly LOAD SPLIT VISION to create child process: ').strip() != 'LOAD SPLIT VISION':
        raise SystemExit('Not armed. No process started.')

    argv = [sys.executable, str(Path(__file__).resolve()),
            '--vision-child', '--playback-file', str(playback),
            '--ready-file', str(ready), '--vision-csv', str(v_csv), '--out', str(out)]
    child = None
    child_exit_during_egm = threading.Event()
    stop_watch = threading.Event()
    exited_in_parent = None
    logf = None
    probe_error = None
    try:
        logf = console.open('w', encoding='utf-8')
        child = subprocess.Popen(argv, cwd=str(ROOT), stdin=subprocess.PIPE,
                                 stdout=logf, stderr=subprocess.STDOUT, text=True,
                                 bufsize=1)
        started_wait = time.perf_counter()
        while time.perf_counter() - started_wait < 35:
            if ready.is_file():
                status = json.loads(ready.read_text(encoding='utf-8'))
                if status.get('status') != 'READY':
                    raise RuntimeError(f'Vision child failed: {status}')
                print('[SPLIT] Vision process READY, pid=', status.get('pid'))
                break
            if child.poll() is not None:
                raise RuntimeError(f'Vision child exited before ready (code {child.returncode}). See {console}')
            time.sleep(0.15)
        else:
            raise RuntimeError(f'Vision did not start in 35 s. See {console}')

        def watch_child() -> None:
            while not stop_watch.wait(0.5):
                if child.poll() is not None:
                    child_exit_during_egm.set()
                    print('[WARNING] VISION CHILD EXITED DURING EGM; A/B RUN INVALID. Stop RAPID safely.')
                    break

        # EGM continues to receive console VC ONLY / START commands EXACTLY as original probe.
        watcher = threading.Thread(target=watch_child, daemon=True)
        watcher.start()
        print('[SPLIT] Vision process active. Launching UNMODIFIED Constant-X EGM probe.')
        spec = importlib.util.spec_from_file_location('egm_vc_split_original_constant_probe', PROBE)
        probe = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(probe)
        before = sys.argv
        sys.argv = [str(PROBE), '--live-vc', '--speed-mm-s', str(args.speed_mm_s),
                    '--distance-mm', str(args.distance_mm), '--pairs', str(args.pairs),
                    '--out', str(out)]
        try:
            probe.main()
        finally:
            sys.argv = before
    except BaseException as exc:
        probe_error = f'{type(exc).__name__}: {exc}'
        raise
    finally:
        stop_watch.set()  # Clean shutdown is NOT an unexpected child exit.
        if child is not None:
            # Send stop via private pipe; no UDP or robot control in child.
            if child.poll() is None and child.stdin is not None:
                try:
                    child.stdin.write('STOP\n')
                    child.stdin.flush()
                    child.stdin.close()
                except (OSError, BrokenPipeError):
                    pass
            try:
                exited_in_parent = child.wait(timeout=18)
            except subprocess.TimeoutExpired:
                print('[WARNING] Vision child not exiting; terminating child process.')
                child.terminate()
                try:
                    exited_in_parent = child.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    child.kill()
                    exited_in_parent = child.wait(timeout=5)
        if logf is not None:
            logf.close()
        config_file = out.with_name(out.stem+'_config.json')
        vision_summary_file = v_csv.with_name(v_csv.stem+'_summary.json')
        child_status_file = v_csv.with_name(v_csv.stem+'_child_status.json')
        config = json.loads(config_file.read_text(encoding='utf-8')) if config_file.is_file() else {}
        vision_result = json.loads(vision_summary_file.read_text(encoding='utf-8')) if vision_summary_file.is_file() else {}
        child_result = json.loads(child_status_file.read_text(encoding='utf-8')) if child_status_file.is_file() else {}
        valid = (probe_error is None and config.get('ended_stage') == 'FINISHED'
                 and not config.get('abort_reason') and exited_in_parent == 0
                 and not child_exit_during_egm.is_set()
                 and vision_result.get('vision_operational_at_end_of_probe') is True
                 and child_result.get('status') == 'RUNNING')
        atomic_json(summary, {
            'test':'Constant-X 150 mm/s + Vision worker as SEPARATE process; no GUI',
            'valid_run':bool(valid), 'probe_ended_stage':config.get('ended_stage'),
            'probe_abort_reason':config.get('abort_reason'), 'probe_error':probe_error,
            'child_exit_code':exited_in_parent,
            'child_exited_early':child_exit_during_egm.is_set(),
            'child_final_status':child_result.get('status'),
            'vision_frames':vision_result.get('vision_frames'),
            'vision_poses':vision_result.get('vision_poses'),
            'vision_operational_at_end':vision_result.get('vision_operational_at_end_of_probe'),
            'vision_source':str(playback),
            'egm_probe_sha256':sha256(PROBE),
            'vision_wrapper_sha256':sha256(VISION_WRAPPER),
            'separate_python_processes':True,
            'vision_control_connected_to_egm':False,
            'egm_csv':str(out), 'vision_csv':str(v_csv), 'vision_console':str(console),
            'warning':'Separate-process performance comparison, not proof of packet consumption by ABB.'
        })
        print('[SPLIT] EGM log:',out)
        print('[SPLIT] Vision log:',v_csv)
        print('[SPLIT] Summary:',summary)
        print('[SPLIT] Run valid:',valid)
    return 0


def main() -> None:
    parser = make_args()
    args = parser.parse_args()
    if args.vision_child:
        if not args.ready_file or not args.vision_csv or not args.out:
            parser.error('Vision child requires internal file arguments.')
        sys.exit(run_child(args))
    sys.exit(run_parent(args))


if __name__ == '__main__':
    main()
