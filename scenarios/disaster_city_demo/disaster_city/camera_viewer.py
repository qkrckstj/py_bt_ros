"""2 columns x 5 rows of actual YOLO inference frames; no extra inference."""
from pathlib import Path
import time
import pygame


def main():
    pygame.init()
    screen=pygame.display.set_mode((660,1040),pygame.RESIZABLE)
    pygame.display.set_caption('LIMO cameras | YOLO | 2 x 5')
    font=pygame.font.SysFont('sans',16);small=pygame.font.SysFont('sans',13)
    root=Path(__file__).parent/'runtime/cameras'
    cache={};clock=pygame.time.Clock();running=True
    try:
        while running:
            for e in pygame.event.get():
                if e.type==pygame.QUIT or (e.type==pygame.KEYDOWN and e.key==pygame.K_ESCAPE):running=False
            screen.fill((30,32,35));cw=screen.get_width()//2;ch=screen.get_height()//5
            for i in range(10):
                x=(i%2)*cw;y=(i//2)*ch;p=root/f'robot{i+1}.jpg'
                try:
                    stamp=p.stat().st_mtime
                    if i not in cache or cache[i][0]!=stamp:cache[i]=(stamp,pygame.image.load(str(p)).convert())
                except (OSError,pygame.error):pass
                pygame.draw.rect(screen,(65,68,72),(x+2,y+2,cw-4,ch-4),1)
                age=time.time()-cache[i][0] if i in cache else None
                label=f'Robot {i+1} | '+('waiting for camera' if age is None else f'{age:.1f}s ago')
                screen.blit(font.render(label,True,(230,230,230) if age is not None and age<3 else (235,180,90)),(x+8,y+6))
                if i in cache:
                    scale=min((cw-12)/320,(ch-32)/240);w,h=int(320*scale),int(240*scale)
                    screen.blit(pygame.transform.scale(cache[i][1],(w,h)),(x+(cw-w)//2,y+29))
            pygame.display.flip();clock.tick(5)
    finally:pygame.quit()
if __name__=='__main__':main()
