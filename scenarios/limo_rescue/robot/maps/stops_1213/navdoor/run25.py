from precision_ros import Local
from approach25 import approach,locate
import numpy as np, time, asyncio, rclpy
from from_start25 import Door

class Approach(Door, Local):
    def __init__(self):
        Door.__init__(self)
        self.setup_alignment()

    async def measure(self,prior):
        for attempt in range(1,6):
            try:
                batch=await self.sample_once(prior)
                if len(batch)==3:return batch
                reason='stale or inconsistent scans'
            except ValueError as exc:
                reason=str(exc)
            print(f'LiDAR {attempt}/5: {reason}',flush=True)
        raise ValueError('five unreliable measurements; stopped')

    async def sample_once(self,prior):
        await self.pause(.5)
        self.scans=[]
        deadline=time.monotonic()+6
        while len(self.scans)<9 and time.monotonic()<deadline:await self.pause(.1)
        frames=list(self.scans)
        if len(frames)!=9 or self.age(frames[-1])>.45 or self.age(frames[0])>1.6:return []
        m=frames[-1]
        a=m.angle_min+np.arange(len(m.ranges))*m.angle_increment
        batch=[]
        for i in (0,3,6):
            r=np.median([s.ranges for s in frames[i:i+3]],axis=0)
            batch.append(locate(r,a,prior if prior is not None else (batch[0] if batch else None)))
        if np.any(np.ptp(batch,axis=0)>[.008,.008,.015]) or self.age(m)>.8:return []
        return batch

if __name__=='__main__':
    rclpy.init()
    try:
        import sys
        agent=Approach()
        if sys.argv[1:]==['--check']:
            print('measurement only',np.median(asyncio.run(agent.measure(None)),axis=0))
            raise SystemExit(0)
        if sys.argv[1:]:raise SystemExit('Use --check for measurement only')
        try:
            ok=asyncio.run(approach(agent))
        except ValueError as exc:
            print('Stopped:',exc,flush=True)
            ok=False
        print('ALIGNED' if ok else 'NOT ALIGNED')
        raise SystemExit(0 if ok else 2)
    finally:rclpy.shutdown()
