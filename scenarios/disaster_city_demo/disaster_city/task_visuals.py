"""Presentation panels derived solely from the public task snapshot."""
from PIL import Image, ImageDraw, ImageFont

NAMES = {'fire':'FIRE', 'power_box':'POWER BOX', 'hydrant':'HYDRANT',
         'small_debris':'SMALL DEBRIS', 'large_debris':'LARGE DEBRIS',
         'fallen_tree':'FALLEN TREE', 'cordon':'CORDON'}


def panel_values(task):
    percent = max(0, min(100, int(100 * task['progress_s'] / task['seconds'])))
    crew = task['working'] if task['state'] == 'working' else task['arrived']
    rate = (1 + .5 * (task['working'] - task['minimum'])
            if task['state'] == 'working' and task['working'] >= task['minimum'] else 0.)
    return percent, crew, rate, task['state'], task['assigned']


def render_panel(task, path):
    percent, crew, rate, state, assigned = panel_values(task)
    im = Image.new('RGBA', (640, 220), (0,0,0,0)); d = ImageDraw.Draw(im)
    regular='/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf'
    bold='/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf'
    title=ImageFont.truetype(bold,30); body=ImageFont.truetype(regular,27)
    d.rounded_rectangle((1,1,638,218),radius=18,fill=(30,37,43,235),outline=(160,170,177,255),width=2)
    accent=(132,192,159,255) if state in ('working','done') else (216,183,121,255)
    d.text((20,14),NAMES.get(task['kind'],task['kind']),font=title,fill='white')
    d.text((620,14),f'{percent}%',font=title,fill='white',anchor='ra')
    d.rounded_rectangle((20,62,620,91),radius=8,fill=(69,77,84,255))
    if percent:d.rounded_rectangle((20,62,20+6*percent,91),radius=7,fill=accent)
    status='COMPLETE' if state=='done' else f'{rate:.1f}x'
    crew_text=(f"Completed by {task['minimum']} LIMOs" if state=='done' and task.get('require_assigned_slot')
               else f'Crew {crew} / {task["minimum"]} required')
    d.text((20,107),crew_text,font=body,fill='white')
    d.text((620,107),status,font=title,fill=accent,anchor='ra')
    detail=('Task finished' if state=='done' else
            f'Working | assigned {assigned} | max {task["maximum"]}' if rate else
            'Fire grew | support needed' if task.get('escalated') else
            f'Waiting for crew | assigned {assigned}')
    d.text((20,164),detail,font=body,fill=(190,200,207,255))
    # Webots textures use power-of-two dimensions; UV mapping preserves panel aspect.
    im.resize((1024,256), getattr(Image,'Resampling',Image).LANCZOS).save(path)


def render_speech_bubble(path, message, *, robot=None, color=None):
    image = Image.new('RGBA', (512, 256))
    draw = ImageDraw.Draw(image)
    outline = '#7b2a12' if message == 'HELP' else '#164265'
    fill = '#fff0cb' if message == 'HELP' else '#e0f3ff'
    draw.polygon([(213, 73), (256, 8), (299, 73)], fill=outline)
    draw.rounded_rectangle((10, 57, 502, 248), radius=52, fill=fill,
                           outline=outline, width=9)
    draw.polygon([(222, 66), (256, 23), (290, 66)], fill=fill)
    going = message == "I'm going"
    if going:
        # This panel sits north of the robot, so point the tail down.
        image = image.transpose(getattr(Image, 'Transpose', Image).FLIP_TOP_BOTTOM)
        draw = ImageDraw.Draw(image)
    if going and robot is not None:
        fill = tuple(round(255*c) for c in color)
        draw.rounded_rectangle((16, 15, 496, 190), radius=44, fill=fill, outline=outline, width=7)
        draw.polygon([(222, 190), (256, 231), (290, 190)], fill=fill)
        message = f"R{robot+1}  {message}"
    size = 116 if message == 'HELP' else (57 if robot is not None else 75)
    font = ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf', size)
    draw.text((256, 104 if going else 152), message, font=font, fill=outline, anchor='mm')
    image.save(path)


def bubble_position(xy, height, *, above=False, eye=None):
    """Pin the tail to the speaker, even when a task panel is behind it."""
    # The course progress panels are at z=1.0. Draw the speech in front.
    z = 1.18 if above else 1.10
    x, y = xy
    y += .20 if above else -.04
    # Project along the viewpoint ray so a tall panel does not drift sideways
    # relative to the badge when the user zooms the overhead camera.
    anchor_z = .435 if above else .25
    if eye and eye[2] > z:
        ratio = (z-anchor_z)/(eye[2]-anchor_z)
        x += (eye[0]-x)*ratio
        y += (eye[1]-y)*ratio
    return [x, y+height if above else y, z]
