"""Local RViz with the real map, markers, scan and camera panels. No commands."""
import os,sys,subprocess,time,signal
from pathlib import Path
HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parent))
from monitor_stream import Sensors,map_info,get_status
from display_ros import Display
import rclpy

def main(pid):
    # Only attach to the current invocation, never the previous one.
    for _ in range(180):
        bt=get_status()
        if bt and bt['pid']==pid:break
        if not Path('/proc',str(pid)).exists():return
        time.sleep(.25)
    else:return
    run=bt['run']
    processes=[]
    try:
        cameras=['front']
        if cameras:
            processes.append(subprocess.Popen([sys.executable,'-su',str(HERE/'cameras.py'),run,'--raw',*cameras]))
        if os.environ.get('DISPLAY'):
            processes.append(subprocess.Popen(['rviz2','-d',str(HERE/'door_local.rviz')]))
        display=Display()
        sensors=Sensors()
        grid=map_info()
        while rclpy.ok():
            d=get_status()
            if d is None or d['run']!=run:break
            end=time.monotonic()+.19
            while time.monotonic()<end:
                rclpy.spin_once(sensors.node,timeout_sec=.025)
            data=dict(bt=d,**sensors.frame())
            if grid:
                data['grid']=grid
                grid=None
            display.update(data)
        sensors.node.destroy_node()
        display.close()
    finally:
        for p in processes:
            if p.poll() is None:
                p.send_signal(signal.SIGINT if 'rviz2' in p.args else signal.SIGTERM)
        for p in processes:
            try:p.wait(timeout=3)
            except subprocess.TimeoutExpired:p.kill();p.wait()

if __name__=='__main__':main(int(sys.argv[1]))
