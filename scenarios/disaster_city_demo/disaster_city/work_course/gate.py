"""Shared dimensions in metres, in the original WEGO map frame."""
import math

WALL_LEFT, WALL_RIGHT = -1.26, .53
GATE_CENTER_X = -1.51
WALL_Y, WALL_WIDTH = 1.10, .10
LEAD_START = (.50, .04)
SECOND_START = (.02, .69)
THIRD_START = (-1.12, .15)
COLORS = ((.1, .85, 1.), (.9, .2, .8), (1., .76, .04))
BUBBLE = .36
SEPARATION = 2 * BUBBLE


def wall_cells(x, y):
    return (x >= WALL_LEFT) & (x <= WALL_RIGHT) & (abs(y-WALL_Y) <= WALL_WIDTH/2)


def room_reference(source, output):
    """Overlay only the installed green divider on a copy of the room map."""
    from pathlib import Path
    import numpy as np
    import yaml
    from PIL import Image

    source = Path(source)
    meta = yaml.safe_load(source.read_text())
    ox, oy, theta = meta['origin']
    if abs(theta) > 1e-6 or meta.get('negate', 0) or meta.get('mode', 'trinary') != 'trinary':
        raise ValueError('설치 지도 좌표축과 점유 형식을 확인하세요.')
    grid = np.array(Image.open(source.parent / meta['image']).convert('L'))
    row, col = np.indices(grid.shape)
    x = ox + (col+.5) * meta['resolution']
    y = oy + (grid.shape[0]-row-.5) * meta['resolution']
    mask = wall_cells(x, y)
    if not mask.any() or x[mask].min() > WALL_LEFT+.08 or x[mask].max() < WALL_RIGHT-.08:
        raise ValueError('실물 지도 안에 합류 벽을 배치할 수 없습니다.')
    output.mkdir(parents=True, exist_ok=True)
    grid[mask] = 0
    Image.fromarray(grid).save(output/'gate.pgm')
    meta['image'] = 'gate.pgm'
    (output/'gate.yaml').write_text(yaml.safe_dump(meta))


def warning_indices(positions):
    return {i for i, p in enumerate(positions)
            if any(i != j and bubble_warning(math.dist(p, q))
                   for j, q in enumerate(positions))}


def validate_start(pose):
    x, y, yaw = pose
    if not (.20 <= x <= .85 and -.10 <= y <= .17
            and abs(math.remainder(yaw - math.pi, math.tau)) <= math.radians(42)
            and math.dist((x,y), SECOND_START) >= SEPARATION + .06):
        raise ValueError('기존 문을 지난 직후 출구 쪽을 향하게 다시 배치하세요. '
                         f'측정 자세 ({x:.2f}, {y:.2f}, {math.degrees(yaw):.1f}°)')


def bubble_warning(distance):
    """Only light up when less than 4.5 cm separates the two rims."""
    return distance <= SEPARATION + .040
