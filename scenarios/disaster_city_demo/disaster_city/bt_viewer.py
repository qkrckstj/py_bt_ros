"""Read-only live city BT viewer using the project's original renderer."""
import copy
import json
import os
from pathlib import Path
import time
import pygame
from webots_ros2_limo.exploration_viewer import load_renderer, SnapshotNode


def main():
    renderer = load_renderer(Path(os.environ.get('CITY_BT_REPO', str(Path(__file__).resolve().parents[3]))))
    path = Path(__file__).resolve().parent/'runtime/latest.json'
    pygame.init()
    screen = pygame.display.set_mode((1280, 850), pygame.RESIZABLE)
    pygame.display.set_caption('City BT | Team + Robots | Original py_bt_ros renderer')
    font = pygame.font.SysFont(renderer.FONT_NAME, 17)
    viewers = {}
    selected = 0
    state = {}
    clock = pygame.time.Clock()
    running = True
    try:
        while running:
            try:
                state = json.loads(path.read_text())
            except (OSError, ValueError):
                pass
            robots = state.get('robots', [])
            labels = ['Team BT'] + [r['name'] for r in robots]
            selected = min(selected, len(labels)-1)
            buttons = [pygame.Rect(5+(i%8)*155, 5+(i//8)*38, 148, 33) for i in range(len(labels))]
            if selected not in viewers:viewers[selected]=renderer.BTViewer(direction='Horizontal')
            viewer = viewers[selected]
            events = []
            for event in pygame.event.get():
                if event.type == pygame.QUIT:
                    running = False
                elif event.type == pygame.MOUSEBUTTONDOWN and event.button == 1 and event.pos[1]<82:
                    for i, rect in enumerate(buttons):
                        if rect.collidepoint(event.pos): selected = i
                else: events.append(event)
            running = running and viewer.handle_events(events)
            screen.fill(renderer.BG_COLOR)
            for i,rect in enumerate(buttons):
                pygame.draw.rect(screen, (215,230,245) if i==selected else (238,238,238), rect)
                screen.blit(font.render(labels[i], True, (30,30,30)), (rect.x+8,rect.y+7))
            age = time.time()-path.stat().st_mtime if path.exists() else 0
            info = f"{state.get('phase','Waiting')} | Time {state.get('time_s',0):.1f}s | Data age {age:.1f}s"
            if selected:
                r=robots[selected-1]
                info += f" | {r['role']} / {r['state']} | Task {r.get('task')} | {r.get('nav_status','')}"
                trees=state.get('robot_bts',[])
                tree=trees[selected-1] if selected<=len(trees) else None
            else:
                tree=copy.deepcopy(state.get('team_bt'))
                if tree and state.get('allocation_bt'):
                    for child in tree.get('children',[]):
                        if child['name']=='AssignFromPublicState':child['children']=[state['allocation_bt']]
                info += ' | '+state.get('policy','')
            screen.blit(font.render(info,True,(30,30,30)),(12,85))
            area=screen.subsurface(pygame.Rect(0,115,screen.get_width(),max(1,screen.get_height()-150)))
            if tree:viewer.render_tree(area,SnapshotNode(tree))
            screen.blit(font.render('Select tab | Drag: pan | Wheel: zoom | R: reset | Esc: close viewer only',True,(70,70,70)),(12,screen.get_height()-26))
            pygame.display.flip()
            clock.tick(10)
    finally:pygame.quit()

if __name__=='__main__':main()
