"""Sequential, matched actual-YOLO Webots evaluations, preserving every run."""
import argparse,json,os,signal,subprocess,time,hashlib,shutil
from pathlib import Path
ROOT=Path(__file__).resolve().parents[2]
def read(p):
 try:return json.loads(p.read_text())
 except (OSError,ValueError):return None

def main():
 p=argparse.ArgumentParser();p.add_argument('--model',required=True);p.add_argument('--wait-training',action='store_true');p.add_argument('--out',default='disaster_city/results/yolo_three_way');a=p.parse_args()
 model=Path(a.model).resolve();out=Path(a.out).resolve();out.mkdir(parents=True,exist_ok=True)
 def status(**kw):(out/'status.json').write_text(json.dumps(kw,indent=2))
 if a.wait_training:
  wait_start=time.monotonic()
  while not (model.exists() and (model.parent/'training.json').exists()):
   if time.monotonic()-wait_start>7200:
    status(phase='training_wait_timeout',model=str(model));return
   status(phase='waiting_for_training',model=str(model));time.sleep(10)
 profile=ROOT/'disaster_city/profiles/junyong_10_regions'
 fingerprint=hashlib.sha256(b''.join((profile/f).read_bytes() for f in ('scenario.json','city.pgm','truth.pgm','city.wbt'))).hexdigest()
 manifest=dict(profile=str(profile),profile_sha256=fingerprint,model_sha256=hashlib.sha256(model.read_bytes()).hexdigest(),conditions='10 robots, hidden tasks, actual YOLO, same seed/map/battery/peer guard, fast mode',results=[])
 (out/'manifest.json').write_text(json.dumps(manifest,indent=2))
 for number,policy in enumerate(('distance','hungarian','ppo')):
  folder=out/policy;folder.mkdir(exist_ok=True);runtime=ROOT/'disaster_city/runtime'
  for name in ('latest.json','result.json'):
   if (runtime/name).exists():shutil.copy2(runtime/name,folder/('previous_'+name));(runtime/name).unlink()
  env=os.environ.copy();env.update(DISPLAY=':0',ROS_DOMAIN_ID=str(181+number),CITY_YOLO='1',CITY_PHYSICS_THREADS='16',CITY_WEBOTS_MODE='fast',CITY_TASK_WINDOW='0',CITY_SCENARIO_DIR=str(profile),CITY_RUNTIME_PYTHON=os.environ.get('CITY_RL_PYTHON',str(ROOT/'.venv/bin/python')),PYTHONPATH=os.environ.get('CITY_EXTRA_PYTHONPATH','')+':'+str(ROOT)+':'+env.get('PYTHONPATH',''))
  for name in ('CITY_PPO_MODEL','CITY_ALLOCATOR','CITY_MEDIA_DIR','CITY_EXIT_AFTER_RECORDING'):env.pop(name,None)
  if policy=='ppo':env['CITY_PPO_MODEL']=str(model)
  if policy=='hungarian':env['CITY_ALLOCATOR']='hungarian'
  started=time.monotonic();first=None;result=None
  with (folder/'launch.log').open('w') as log:
   proc=subprocess.Popen(['bash','scripts/run_disaster_city.sh'],cwd=ROOT,env=env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
   try:
    while proc.poll() is None:
     obs=read(runtime/'latest.json')
     if obs and obs.get('phase')=='RUNNING' and first is None:first=time.monotonic()
     result=read(runtime/'result.json')
     status(phase='evaluating',policy=policy,mission_phase=(obs or {}).get('phase'),sim_seconds=(obs or {}).get('time_s'),wall_seconds=time.monotonic()-started)
     if result:break
     if first is None and time.monotonic()-started>360:break
     if time.monotonic()-started>14400:break
     time.sleep(5)
    if result is None:result=dict(phase='RUNTIME_FAILURE' if proc.poll() is not None else 'WALL_TIMEOUT',last_state=read(runtime/'latest.json'))
   finally:
    if proc.poll() is None:
     os.killpg(proc.pid,signal.SIGINT)
     try:proc.wait(timeout=35)
     except subprocess.TimeoutExpired:os.killpg(proc.pid,signal.SIGKILL);proc.wait()
  result.update(comparison_policy=policy,wall_seconds=time.monotonic()-started)
  (folder/'result.json').write_text(json.dumps(result,indent=2))
  for name in ('latest.json','events.jsonl'):
   if (runtime/name).exists():shutil.copy2(runtime/name,folder/name)
  manifest['results'].append(result);(out/'manifest.json').write_text(json.dumps(manifest,indent=2));time.sleep(3)
 status(phase='finished',results=manifest['results'])
if __name__=='__main__':main()
