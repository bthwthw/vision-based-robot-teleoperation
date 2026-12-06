"""Split-process launcher for the EXISTING vision-based robot teleoperation app.

Run from project root:
    python tools/main_split_process.py
    python tools/main_split_process.py --no-rws

This launcher changes neither main.py nor source worker files.  It reuses the
main.py GUI, perception/RWS workers, and original src.worker_direct_egm logic.
The EGM worker alone runs in a spawned Python process with latest-only IPC.
ROBOTSTUDIO VIRTUAL CONTROLLER ONLY. Not safety-rated, not for a real robot.
"""
import sys
from pathlib import Path

PROJECT = Path(__file__).resolve().parents[1]
if str(PROJECT) not in sys.path:
    sys.path.insert(0, str(PROJECT))


def main():
    if sys.platform != 'win32':
        raise SystemExit('This launcher is for the current Windows + RobotStudio VC project only.')
    from src.egm_process_bridge import configure_main
    import main as original_main

    if not all(hasattr(original_main, name) for name in ('TeleopSystem', 'DirectEgmWorker', 'main')):
        raise SystemExit('main.py structure is incompatible. Original files unchanged.')
    if getattr(original_main, 'BACKEND', None) != 'egm':
        raise SystemExit('Expected Direct EGM BACKEND="egm". Original files unchanged.')
    from src.orientation_control import ToolRotation
    if not hasattr(ToolRotation(), 'alpha_world'):
        raise SystemExit(
            'Source version mismatch: worker_direct_egm.py expects ToolRotation.alpha_world. '
            'Check src/orientation_control.py in your active checkout. Nothing was modified.')

    print('=== VISION-BASED TELEOP: SPLIT-PROCESS (ROBOTSTUDIO VC ONLY) ===')
    print('[ISOLATION] No hard-coded source SHA256; no source edits.')
    print('[SAFETY] No physical robot. Ensure RAPID EGM and workspace are correct.')
    print('[SAFETY] GUI SPACE must be held with window focused; GUI stall releases clutch.')
    print('[CONTROL] Press ESC to close; use RobotStudio to safely stop RAPID.')
    configure_main(original_main)
    original_main.main()


if __name__ == '__main__':
    main()
