"""Backend-neutral, bounded BT navigation recovery. Angles in radians."""
from math import radians, isfinite, copysign

async def navigate(agent, target, attempts):
    if not 1 <= attempts <= 5:
        raise ValueError("invalid attempt limit")
    for i in range(attempts+1):
        distance, yaw = await agent.sample(target)
        if not all(map(isfinite,(distance,yaw))) or distance < 0:
            return False
        if target=='door' and .04<distance<.12:
            agent.report('near door: stop rather than plan a short turnaround')
            return False
        if i and rotating and abs(yaw) > previous + radians(1):
            agent.report('rotation error increased')
            return False
        if distance <= .04 and abs(yaw) <= radians(3):
            return True
        if i == attempts:
            return False
        rotating = distance <= .04
        previous = abs(yaw)
        # Use a partial correction. Never replay the original signed angle.
        correction = copysign(min(.6*abs(yaw), radians(8)),yaw) if rotating else None
        agent.report(f'{target} {i+1}/{attempts} distance={distance:.3f} yaw={yaw:.4f} correction={correction}')
        status = await agent.move(target, correction)
        if status not in ('succeeded','aborted'):
            return False
    return False
