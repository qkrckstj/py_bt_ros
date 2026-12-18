"""Run the camera display until its RViz window closes. No BT or motion nodes."""
import subprocess, signal
from pathlib import Path
import cameras
from monitor_stream import get_status

def active():
    return (get_status() or {}).get('state') == 'running'

if active():
    raise SystemExit('BT already active')
viewer=subprocess.Popen(['rviz2','-d',str(Path(__file__).with_name('front_only.rviz'))])
try:
    # The standalone view belongs to this viewer, independent of BT status files.
    cameras.get_status=lambda: {'run':'front_only'} if viewer.poll() is None and not active() else None
    cameras.main('front_only',['front'])
finally:
    if viewer.poll() is None:
        viewer.send_signal(signal.SIGINT)
        try: viewer.wait(timeout=5)
        except subprocess.TimeoutExpired: viewer.terminate()
