"""Reuse ROS environment and file resolution. Keep the specialized release check separate."""
import json
import subprocess
import select
import time

WORKER = """
import sys,json,subprocess,runpy
from pathlib import Path
helper=Path("/workspace/omx_fire_home/omx_lines_20261216_200709/lines.py")
check=None
if helper.is_file() and (helper.parent/'build/omx_lines').is_file():
    check=runpy.run_path(str(helper))['LineChecks'](sys.argv[1],sys.argv[2])
try:
    for line in sys.stdin:
        request=json.loads(line)
        if check is not None and not request['release']:
            values=list(map(float,request['angles']))
            check(values[:6],values[6:])
            print(json.dumps([0,['FIRE_LINE_OK']]),flush=True)
            continue
        binary='/workspace/omx_fire_home/'+('fire_release_v1' if request['release'] else 'fire_return_v1')
        result=subprocess.run([binary,sys.argv[1],sys.argv[2],*request['angles'],'--check-line'],
                              stdout=subprocess.PIPE,text=True,timeout=40)
        print(json.dumps([result.returncode,result.stdout.splitlines()]),flush=True)
finally:
    if check is not None:
        check.close()
"""
LAUNCH = """desc=$(ros2 pkg prefix --share open_manipulator_description) &&
cfg=$(ros2 pkg prefix --share open_manipulator_moveit_config) &&
exec python3 -u -c "$1" "$desc/urdf/omx_f/omx_f.urdf" "$cfg/config/omx_f/omx_f.srdf"
"""

class Checker:
    def __init__(self):
        self.proc=subprocess.Popen(['docker','exec','-i','open_manipulator','bash','-ic',LAUNCH,
                                    'fire_checker',WORKER],stdin=subprocess.PIPE,stdout=subprocess.PIPE,text=True)

    def __call__(self,current,goal,*,line_only=False,release_only=False):
        if not line_only or len(current)!=6 or len(goal)!=6:
            raise ValueError('Expected a six-axis line check')
        start=time.monotonic()
        self.proc.stdin.write(json.dumps(dict(release=release_only,angles=list(map(str,(*current,*goal)))))+'\n')
        self.proc.stdin.flush()
        if not select.select([self.proc.stdout],[],[],45)[0]:
            raise SystemExit('OMX 경로 검사 시간 초과')
        reply=self.proc.stdout.readline()
        if not reply:
            raise SystemExit('OMX 경로 검증 실패')
        code,lines=json.loads(reply)
        if code or 'FIRE_LINE_OK' not in lines:
            raise SystemExit('OMX 경로 검증 실패')
        print('경로 검사 %.3fs'%(time.monotonic()-start),flush=True)
        return lines

    def close(self):
        self.proc.stdin.close()
        try:self.proc.wait(timeout=4)
        except subprocess.TimeoutExpired:
            self.proc.terminate()
            self.proc.wait(timeout=5)
        self.proc.stdout.close()
