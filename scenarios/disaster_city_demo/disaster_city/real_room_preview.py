"""Static layout and route check illustration, without starting any robot."""
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

def draw_preview(dst,cfg,room,physical,shared):
    bounds=cfg['robot_goal_bounds']['0'];x0,y0,x1,y1=bounds
    fig,(city,detail)=plt.subplots(1,2,figsize=(13,7.5),gridspec_kw={'width_ratios':[1.25,1]})
    city.imshow(np.asarray(shared.image),cmap='gray',vmin=0,vmax=254,extent=(-10,10,-10,10))
    city.add_patch(Rectangle((x0,y0),x1-x0,y1-y0,fill=False,ec='#3d8c79',lw=2,ls='--'))
    city.set_title('20 x 20 m city | virtual robots can cross the boundary')
    city.scatter(*zip(*cfg['starts'][1:]),s=22,c='#3e77ad',label='Virtual robots: bottom-center start')
    city.scatter(*cfg['starts'][0],s=30,c='#387c60',label='Real robot: preview anchor')
    detail.imshow(room,cmap='gray',vmin=0,vmax=254,extent=(x0,x1,y0,y1),interpolation='nearest')
    detail.set_title(f'Measured room | {x1-x0:.2f} x {y1-y0:.2f} m | scale 1:1')
    for ax in (city,detail):
        for t in cfg['tasks']:
            if not t.get('mr_area'):continue
            x,y=t['xy'];color='#bd7c43' if t['kind']=='fire' else '#786f65'
            ax.scatter(x,y,c=color,s=55,marker='s',zorder=4)
            if ax is detail:
                ax.text(x+.12,y+.13,'Fire' if t['kind']=='fire' else 'Small debris',fontsize=10,color='#392d24')
                ax.scatter(*zip(*t['work_positions']),facecolors='none',edgecolors=color,s=30)
        ax.set_aspect('equal');ax.set_xlabel('x (m)');ax.set_ylabel('y (m)');ax.grid(alpha=.13)
    fire=next(t for t in cfg['tasks'] if t.get('mr_area') and t['kind']=='fire')
    for grid,start,end,color,label in [(shared,cfg['starts'][1],fire['work_positions'][0],'#3e77ad','Virtual route into the room'),
                                      (physical,cfg['starts'][0],fire['work_positions'][-1],'#387c60','Real-robot route inside the room')]:
        path=grid.path(start,end)
        for ax in (city,detail):ax.plot(*zip(*path),color=color,lw=2,label=label)
    detail.set_xlim(x0-.15,x1+.15);detail.set_ylim(y0-.15,y1+.15)
    city.legend(loc='upper center',bbox_to_anchor=(.5,-.10),fontsize=8,ncol=2)
    detail.text(.5,-.13,'Layout / routing check only. No live driving performed.',transform=detail.transAxes,ha='center',fontsize=9,color='#555555')
    fig.tight_layout();fig.savefig(dst/'room_layout.png',dpi=150,bbox_inches='tight');plt.close(fig)
