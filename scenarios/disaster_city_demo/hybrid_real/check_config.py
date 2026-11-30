"""Offline validation only: no ROS, sockets, Webots, or robot connection."""
import json
from pathlib import Path
from hybrid_config import validate_config,render_maze
root=Path(__file__).resolve().parent
c=json.loads((root/'config/environment.json').read_text())
validate_config(c)
world=render_maze(c,root.parent/'protos/LimoFourDiff.proto',root/'moon/protos/LimoReplica.proto')
assert 'DEF HYBRID_BASE' in world and 'DEF HYBRID_REAL_REGION' in world
print('OK: physical region, starts, base, initial radio connectivity and world placement')
print('No robot connection or motion was started.')
