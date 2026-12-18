"""Show the actual LIMO sequence through the laptop's py_bt_ros renderer."""
import json,math,os,sys,time,threading,queue,subprocess
from pathlib import Path
from types import SimpleNamespace
os.environ.setdefault('SDL_VIDEO_WINDOW_POS','48,85')
import pygame as pg
from display_ros import Display
sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from modules import bt_visualiser as vis

class Node:
    def __init__(self,name,status,children=None):
        self.name=name
        self.type='Control' if children is not None else 'Action'
        if children is not None:
            self.children=children
        self.status=SimpleNamespace(name={'pending':'UNKNOWN','interrupted':'FAILURE'}.get(status,status.upper()))

def draw(screen,viewer,font,data,stale):
    b=data['bt']
    steps=[Node(k,v) for k,v in b['steps'].items()]
    tree=Node('Sequence',b['state'],steps)
    width,height=screen.get_size()
    if width<80 or height<140:return
    screen.fill('#132035')
    color='#FFD183' if b['preview'] else '#55E7BA'
    mode='PREVIEW' if b['preview'] else 'LIVE'
    if stale:
        color='#FFD183'
        mode='DISCONNECTED'
    idx=sum(v=='success' for v in b['steps'].values())
    run=f"{mode}    /    {b['state'].upper()}    {idx} of {len(steps)}"
    screen.blit(font.render('LIMO   /   OpenDoorAndReturn',True,'white'),(18,14))
    img=font.render(run,True,color)
    screen.blit(img,(width-img.get_width()-18,14))
    viewer.render_tree(screen.subsurface((0,46,width,height-107)),tree)
    p=None if stale else data.get('pose')
    detail='Waiting for map TF' if not p else f"X {p[0]:.2f} m    Y {p[1]:.2f} m    Yaw {math.degrees(p[2]):.1f}°    LiDAR {len(data.get('xy',[]))} pts"
    screen.blit(font.render(detail,True,'#D9E4F2'),(18,height-54))
    screen.blit(font.render('Drag / wheel to zoom     R reset     Esc closes viewers only',True,'#A7B9CC'),(18,height-29))
    pg.display.flip()

def reader(q):
    for line in sys.stdin:
        q.put(json.loads(line))
    q.put(None)

def main():
    pg.display.init();pg.font.init()
    pg.display.set_caption('LIMO  |  Pygame BTViewer  ·  py_bt_ros')
    screen=pg.display.set_mode((626,925),pg.RESIZABLE)
    # Use the installed renderer in this process only. Long action names need wider boxes.
    vis.NODE_WIDTH=210
    vis.X_SPACING=60
    vis.Y_SPACING=55
    viewer=vis.BTViewer(direction='Horizontal')
    font=pg.font.SysFont(vis.FONT_NAME,17)
    print('Pygame renderer:',vis.__file__,flush=True)
    q=queue.Queue()
    threading.Thread(target=reader,args=(q,),daemon=True).start()
    ros=Display()
    rviz=None
    current=None
    last=time.monotonic()
    clock=pg.time.Clock()
    try:
        while True:
            events=pg.event.get()
            if any(e.type==pg.QUIT or (e.type==pg.KEYDOWN and e.key==pg.K_q) for e in events):return
            if not viewer.handle_events(events):return
            while not q.empty():
                current=q.get()
                if current is None:return
                last=time.monotonic()
                ros.update(current)
                if rviz is None:
                    rviz=subprocess.Popen(['rviz2','-d',str(Path(__file__).with_name('door.rviz'))],stdin=subprocess.DEVNULL)
            if current:
                age=time.monotonic()-last
                draw(screen,viewer,font,current,age>2 and current['bt']['state']=='running')
                if age>20:return
            clock.tick(15)
    finally:
        if rviz and rviz.poll() is None:
            rviz.terminate()
            try:rviz.wait(timeout=2)
            except subprocess.TimeoutExpired:rviz.kill();rviz.wait()
        ros.close()
        pg.quit()

if __name__=='__main__':main()
