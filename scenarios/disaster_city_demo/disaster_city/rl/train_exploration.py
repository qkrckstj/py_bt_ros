"""Train PPO on hidden-task range/LOS simulation; evaluate later with real YOLO."""
import argparse,json,time,hashlib
from pathlib import Path
import torch
from sb3_contrib import MaskablePPO
from stable_baselines3.common.monitor import Monitor
from stable_baselines3.common.callbacks import CheckpointCallback
from .exploration_env import ExplorationEnv

def main():
 p=argparse.ArgumentParser();p.add_argument('--steps',type=int,default=16384);p.add_argument('--out',default='disaster_city/rl/results/ppo_exploration');p.add_argument('--resume');a=p.parse_args()
 out=Path(a.out);out.mkdir(parents=True,exist_ok=True);torch.set_num_threads(2)
 env=Monitor(ExplorationEnv('disaster_city/profiles/junyong_10_regions'),str(out/'monitor.csv'))
 model=MaskablePPO.load(a.resume,env=env) if a.resume else MaskablePPO('MlpPolicy',env,n_steps=256,batch_size=64,n_epochs=5,gamma=.999,ent_coef=.02,policy_kwargs=dict(net_arch=[128,128]),device='cpu',seed=0,verbose=1)
 start=time.monotonic();model.learn(total_timesteps=a.steps,reset_num_timesteps=not bool(a.resume),callback=CheckpointCallback(save_freq=1024,save_path=str(out/'checkpoints')))
 model.save(out/'ppo_allocation');(out/'training.json').write_text(json.dumps(dict(steps=model.num_timesteps,wall_seconds=time.monotonic()-start,perception='range/LOS surrogate; Webots evaluation uses actual YOLO',tasks_known=False,observations=env.observation_space.shape,actions=env.action_space.n),indent=2));env.close()
if __name__=='__main__':main()
