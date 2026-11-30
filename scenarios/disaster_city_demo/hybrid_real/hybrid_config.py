"""Single source of truth for real region, virtual starts and base placement."""
import math,re
from ownership import Layout

def validate_config(c):
    layout=Layout(bounds=tuple(c['bounds']),real_bounds=tuple(c['real_bounds']),resolution=c['resolution'],real_offset=tuple(c['real_offset']))
    if not layout.goal_allowed('robot1',c['real_offset'],.34):raise ValueError('Real start outside physical region')
    if len(c['base'])!=2 or not all(math.isfinite(v) for v in c['base']):raise ValueError('Invalid base')
    a,b,d,e=c['bounds']
    if not (a<c['base'][0]<d and b<c['base'][1]<e):raise ValueError('Base outside map')
    if set(c['sim_starts'])!={'robot2','robot3','robot4'}:raise ValueError('Three virtual starts required')
    for name,p in c['sim_starts'].items():
        if not layout.goal_allowed(name,p,.3):raise ValueError('Virtual start overlaps real region: '+name)
    poses=[c['real_offset'][:2],*[p[:2] for p in c['sim_starts'].values()]]
    if any(math.dist(p[:2],q[:2])<.65 for i,p in enumerate(poses) for q in poses[i+1:]):raise ValueError('Overlapping starts')
    from webots_ros2_limo.exploration_radio import RadioNetwork
    if not RadioNetwork(c['base'],c['radio_range']).graph(dict(zip(['robot1','robot2','robot3','robot4'],poses)))['all_connected']:
        raise ValueError('Starts must connect to base by radio')
    return layout

def render_world(text,c):
    validate_config(c)
    poses={'robot1':c['real_offset'],**{n:[*p[:2],p[2] if len(p)>2 else 0.] for n,p in c['sim_starts'].items()}}
    for i,(name,p) in enumerate(poses.items(),1):
        pattern=rf'(DEF LIMO_{i} Limo(?:Replica|FourDiff)\s*\{{)(.*?)(\}})'
        def patch(m):
            body=re.sub(r'translation\s+[-\d.eE+]+\s+[-\d.eE+]+\s+[-\d.eE+]+',f'translation {p[0]} {p[1]} .1482',m[2])
            body=re.sub(r'rotation\s+[-\d.eE+]+\s+[-\d.eE+]+\s+[-\d.eE+]+\s+[-\d.eE+]+',f'rotation 0 0 1 {p[2]}',body)
            return m[1]+body+m[3]
        text,count=re.subn(pattern,patch,text,count=1,flags=re.S)
        if count!=1:raise ValueError('Missing world robot '+name)
    a,b,d,e=c['real_bounds'];x,y=c['base']
    text+=f'\nDEF HYBRID_BASE Pose {{ translation {x} {y} .06 children [ Shape {{ appearance PBRAppearance {{ baseColor .1 .7 1 roughness 1 metalness 0 }} geometry Box {{ size .35 .35 .12 }} castShadows FALSE }} ] }}\n'
    points=' '.join(f'{u} {v} .025' for u,v in [(a,b),(d,b),(d,e),(a,e)])
    text+=f'\nDEF HYBRID_REAL_REGION Shape {{ appearance Appearance {{ material Material {{ emissiveColor 1 .3 .1 }} }} geometry IndexedLineSet {{ coord Coordinate {{ point [ {points} ] }} coordIndex [ 0 1 2 3 0 -1 ] }} castShadows FALSE }}\n'
    return text


def maze_walls():
    """Original nine-room maze; empty and seal its bottom-left room."""
    from webots_ros2_limo.exploration_world import layout
    _, walls = layout('complex')
    walls = [(x,y,sx,sy) for x,y,sx,sy in walls
             if not (-12 < x-sx/2 and x+sx/2 < -4
                     and -12 < y-sy/2 and y+sy/2 < -4)]
    # Two door plugs overlap jambs; no passage remains in either separator.
    return walls + [(-8.,-4.,2.04,.22),(-4.,-7.,.22,2.04)]


def render_maze(c, proto, replica):
    from webots_ros2_limo.exploration_shadow_world import complex_shadow_world
    validate_config(c)
    text=complex_shadow_world(proto, walls=maze_walls())
    text=text.replace('WorldInfo {',f'EXTERNPROTO "{replica}"\nWorldInfo {{',1)
    poses={'robot1':c['real_offset'],**c['sim_starts']}
    for i,(name,p) in enumerate(poses.items(),1):
        model='LimoReplica' if name=='robot1' else 'LimoFourDiff'
        controller='' if name=='robot1' else 'controller "<extern>"'
        text+=f'\nDEF LIMO_{i} {model} {{ translation {p[0]} {p[1]} .1482 rotation 0 0 1 {p[2]} name "{name}" {controller} }}\n'
    # Original base pad, outside the physical room.
    text+='Solid { name "base_pad" translation 0 -9.5 .005 children [ Shape { appearance PBRAppearance { baseColor .12 .3 .52 roughness 1 metalness 0 } geometry Box { size 5.5 3 .01 } castShadows FALSE } ] }\n'
    return render_world(text,c)
