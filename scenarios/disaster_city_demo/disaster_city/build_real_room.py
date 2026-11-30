"""Reproducible 1:1 saved-SLAM room insertion into the 20 m city.
No physical robot is launched or armed by this builder.
"""
import copy,json,math,re,shutil
from pathlib import Path
import cv2
import numpy as np
from PIL import Image,ImageDraw
import yaml
from .grid import CityGrid
ROOT=Path(__file__).resolve().parent
NUM=r'[-+]?(?:\d*\.\d+|\d+)(?:[eE][-+]?\d+)?'

def blocks(text):
    """Top-level DEF nodes in this generated world (nested DEFs stay in the node)."""
    result=[];pos=0
    while m:=re.search(r'^DEF (\w+) (\w+)\s*\{',text[pos:],re.M):
        a=pos+m.start();end=pos+m.end();depth=1
        while depth:
            depth+=(text[end]=='{')-(text[end]=='}');end+=1
        result.append((m[1],m[2],a,end,text[a:end]));pos=end
    return result

def align(source):
    im=np.array(Image.open(source));mask=(im<80).astype('uint8')*255
    lines=cv2.HoughLinesP(mask,1,np.pi/720,25,minLineLength=28,maxLineGap=8)[:,0]
    samples=[]
    for x,y,u,v in lines:
        angle=math.degrees(math.atan2(v-y,u-x));error=(angle+45)%90-45
        if abs(error)<12:samples.append((error,math.hypot(u-x,v-y)))
    samples.sort();total=sum(w for _,w in samples);cum=0
    for angle,w in samples:
        cum+=w
        if cum>=total/2:break
    h,w=im.shape;canvas=max(h,w)+30
    M=cv2.getRotationMatrix2D((w/2,h/2),angle,1.)
    M[:,2]+=np.array([(canvas-w)/2,(canvas-h)/2])
    rotated=cv2.warpAffine(im,M,(canvas,canvas),flags=cv2.INTER_NEAREST,borderValue=205)
    ys,xs=np.where((rotated<80)|(rotated>240));x0,x1=xs.min()-2,xs.max()+3;y0,y1=ys.min()-2,ys.max()+3
    cropped=rotated[y0:y1,x0:x1].copy();M[:,2]-=[x0,y0]
    # Project only the two long side-wall bands onto vertical center lines.
    # Preserve gaps, short internal partitions and free-space observations.
    binary=(cropped<80).astype('uint8');vlines=cv2.HoughLinesP(binary*255,1,np.pi/720,22,minLineLength=35,maxLineGap=5)
    walls=[]
    if vlines is not None:
        for a,b,c,d in vlines[:,0]:
            if abs(c-a)<=4 and abs(d-b)>=35:walls.append(((a+c)/2,min(b,d),max(b,d),abs(d-b)))
    targets=[]
    for side in (0,1):
        candidates=[z for z in walls if (z[0]<cropped.shape[1]/2)==(side==0)]
        if candidates:
            x,ya,yb,_=max(candidates,key=lambda z:z[3]);x=int(round(x))
        else:
            # A fragmented opposite wall still shares a dominant outer column.
            lo,hi=(0,12) if side==0 else (cropped.shape[1]-12,cropped.shape[1])
            counts=np.count_nonzero(cropped[:,lo:hi]<80,axis=0)
            if counts.max()<15:continue
            x=lo+int(np.argmax(counts))
        targets.append(x)
        lo=max(0,x-4);hi=min(cropped.shape[1],x+5)
        rows=np.where(np.any(cropped[:,lo:hi]<80,axis=1))[0]
        for y in rows:
            black=np.where(cropped[y,lo:hi]<80)[0]+lo
            cropped[y,black]=254
            cropped[y,max(0,x-1):min(cropped.shape[1],x+2)]=0
    # Close every observed-free / unknown frontier with a one-cell black rim.
    # Keep white interiors; the perimeter is still traversable for virtual robots.
    free=(cropped>240).astype('uint8')
    unknown=((cropped>=80)&(cropped<=240)).astype('uint8')
    rim=(free!=0)&(cv2.dilate(unknown,np.ones((3,3),np.uint8))!=0)
    cropped[rim]=0
    return im,cropped,dict(closed_boundary_pixels=np.argwhere(rim).tolist(),closed_unknown_boundary_cells=int(rim.sum()),rotation_image_deg=float(angle),pixel_affine_original_to_aligned=M.tolist(),side_wall_columns=targets)

def clone_asset(node,prefix,scale,old_center,new_center):
    node=re.sub(r'\b(DEF|USE)\s+(\w+)',lambda m:m[1]+' '+prefix+m[2],node)
    def transform(m):
        values=list(map(float,m[2].split()))
        if m[1].strip()=='translation':
            values=[(values[k]-old_center[k])*scale+new_center[k] for k in range(3)]
        else:values=[v*scale for v in values]
        return m[1]+' '.join(f'{v:.7g}' for v in values)
    # Assets selected below have absolute top-level poses and inline local vertices.
    node=re.sub(r'(\b(?:translation|size)\s+)('+NUM+r'\s+'+NUM+r'\s+'+NUM+r')',transform,node)
    node=re.sub(r'(\bCoordinate\s*\{\s*point\s*\[)([^\]]+)',lambda m:m[1]+re.sub(NUM,lambda n:f'{float(n[0])*scale:.7g}',m[2]),node)
    return node

def rectangles(mask):
    """Merge equal occupied row runs vertically; exact raster footprint."""
    active={};out=[]
    for y,row in enumerate(mask):
        edges=np.diff(np.r_[0,row.astype(int),0]);runs=list(zip(np.where(edges==1)[0],np.where(edges==-1)[0]));next_active={}
        for run in runs:next_active[run]=active.pop(run,(y,y+1));next_active[run]=(next_active[run][0],y+1)
        for (x0,x1),(y0,y1) in active.items():out.append((x0,y0,x1,y1))
        active=next_active
    out.extend((x0,y0,x1,y1) for (x0,x1),(y0,y1) in active.items());return out

def build():
    src=ROOT/'profiles/mr20_known';dst=ROOT/'profiles/mr20_real_room';dst.mkdir(exist_ok=True)
    capture=src/'real_capture';original,room,meta=align(capture/'real_room.pgm');res=.05
    for filename in ('real_room.pgm','real_room.yaml'):shutil.copy2(capture/filename,dst/('source_'+filename))
    source_meta=yaml.safe_load((dst/'source_real_room.yaml').read_text());source_meta['image']='source_real_room.pgm'
    (dst/'source_real_room.yaml').write_text(yaml.safe_dump(source_meta))
    h,w=room.shape;bounds=[-10.,-10.,round(-10+w*res,3),round(-10+h*res,3)]
    Image.fromarray(room).save(dst/'room_aligned.pgm')
    (dst/'room_aligned.yaml').write_text(yaml.safe_dump(dict(image='room_aligned.pgm',resolution=res,origin=[-10.,-10.,0.],negate=0,occupied_thresh=.65,free_thresh=.25,mode='trinary')))
    yy,xx=np.indices(room.shape)
    perimeter=(xx<12)|(xx>=w-12)|(yy<22)|(yy>=h-12)
    for y,x in meta["closed_boundary_pixels"]:perimeter[y,x]=True
    physical_obstacles=room<80
    shared_obstacles=physical_obstacles & ~perimeter
    meta.update(boundary_policy='physical robot constrained; virtual robots may cross perimeter',
                wall_heights_m={'perimeter_display':.8,'interior_assumed':.35},source_resolution_m=res,output_resolution_m=res,scale=1.,room_size_m=[w*res,h*res],city_bounds=bounds,unknown_is_traversable=False)
    origin=source_meta['origin'];affine=np.array(meta['pixel_affine_original_to_aligned'])
    pixel_zero=np.array([-origin[0]/res-.5,original.shape[0]-.5+origin[1]/res,1.])
    u,v=affine@pixel_zero
    meta['source_map_to_city']={'translation_m':[bounds[0]+(u+.5)*res,bounds[3]-(v+.5)*res],
                                'yaw_rad':-math.radians(meta['rotation_image_deg'])}
    meta['side_wall_rectification_max_m']=.2
    (dst/'alignment.json').write_text(json.dumps(meta,indent=2))
    text=(src/'city.wbt').read_text();nodes=blocks(text);assets={n:b for n,_,_,_,b in nodes}
    # Remove the old workshop and all its decorative pieces that overlap the room.
    removed=[]
    for name,kind,a,b,node in reversed(nodes):
        position=re.search(r'\btranslation\s+('+NUM+r')\s+('+NUM+r')\s+('+NUM+r')',node)
        overlaps=position and bounds[0]<=float(position[1])<=bounds[2] and bounds[1]<=float(position[2])<=bounds[3]
        if 'WEST_WORKSHOPS' in name or (overlaps and ('DEBRIS' in name or 'RUBBLE_FRAGMENTS' in name)):
            text=text[:a]+text[b:];removed.append(name)
    # Preserve shared appearance definitions if a removed building owned them.
    olddefs={m[1]:m[0] for m in re.finditer(r'DEF (\w+) PBRAppearance\s*\{[^{}]*\}',(src/'city.wbt').read_text())}
    defs=set(re.findall(r'\bDEF\s+(\w+)',text));uses=set(re.findall(r'\bUSE\s+(\w+)',text))
    for name in uses-defs:
        if name in olddefs:text=text.replace('USE '+name,olddefs[name],1)
    base_images={}
    for name in ('city','truth'):
        arr=np.array(Image.open(src/(name+'.pgm')))
        # Old western workshop's conservative footprint ends in this replaced patch.
        arr[400-h:400,0:w]=np.where(shared_obstacles,0,254)
        base_images[name]=arr
    # Measured perimeter is a non-colliding display; interior obstacles remain solid.
    for category,mask in [('BOUNDARY',physical_obstacles & perimeter),('OBSTACLE',shared_obstacles)]:
        for i,(x0,y0,x1,y1) in enumerate(rectangles(mask)):
            x=-10+(x0+x1)*res/2;y=bounds[3]-(y0+y1)*res/2;sx=(x1-x0)*res;sy=(y1-y0)*res
            height=.8 if category=='BOUNDARY' else .35
            collision=f'boundingObject USE REAL_ROOM_{category}_BOX_{i}' if category=='OBSTACLE' else ''
            transparency=.72 if category=='BOUNDARY' else 0.
            text+=f'\nDEF REAL_ROOM_{category}_{i} Solid {{ translation {x:.4f} {y:.4f} {height/2:.3f} children [ Shape {{ appearance PBRAppearance {{ baseColor .57 .59 .58 transparency {transparency} roughness 1 }} geometry DEF REAL_ROOM_{category}_BOX_{i} Box {{ size {sx:.4f} {sy:.4f} {height:.3f} }} castShadows FALSE }} ] {collision} }}\n'
    cfg=json.loads((src/'scenario.json').read_text());cfg['tasks']=[t for t in cfg['tasks'] if not t.get('mr_area')]
    # Choose free centers in the largest observed component with footprint clearance.
    free=(room>240).astype('uint8');dist=cv2.distanceTransform(free,cv2.DIST_L2,5)*res
    count,labels,stats,_=cv2.connectedComponentsWithStats(free,8);largest=1+np.argmax(stats[1:,cv2.CC_STAT_AREA]);valid=(labels==largest)&(dist>.65)
    def location(u,v,used=()):
        yy,xx=np.where(valid);scores=(xx-u*w)**2+(yy-v*h)**2
        for index in np.argsort(scores):
            p=[round(-10+(xx[index]+.5)*res,3),round(bounds[3]-(yy[index]+.5)*res,3)]
            if all(math.dist(p,q)>1.35 for q in used):return p
        raise ValueError('Not enough observed free space for incidents')
    rubble=location(.33,.67);fire=location(.68,.30,[rubble]);start=location(.3,.82,[fire])
    new=[]
    for kind,center,scale in [('small_debris',rubble,.32),('fire',fire,.42)]:
        original_task=next(t for t in cfg['tasks'] if t['kind']==kind);task=copy.deepcopy(original_task)
        task.update(xy=center,mr_area=True,asset_scale=scale,eligible_robots=list(range(10)),work_zone_radius=.23)
        # Existing incident appearance, compact size; no separate orange work sphere.
        if kind=='small_debris':
            old=[-7.04,-3.7,0.];node=assets['SMALL_DEBRIS_0'];text+='\n'+clone_asset(node,'MR_ROOM_',scale,old,[*center,0.])+'\n'
            task.update(minimum=1,maximum=1)
        else:
            text+='\n'+clone_asset(assets['FIRE_INCIDENT'],'MR_ROOM_',scale,[-8.4666667,6.18,0.],[*center,0.])+'\n'
            task.update(minimum=2,maximum=3)
        # Ring service positions must lie in measured free space and stay separated.
        slots=[]
        for a in np.linspace(0,2*math.pi,16,endpoint=False):
            p=[round(center[0]+.85*math.cos(a),3),round(center[1]+.85*math.sin(a),3)]
            ix=int((p[0]+10)/res);iy=int((bounds[3]-p[1])/res)
            if 0<=ix<w and 0<=iy<h and dist[iy,ix]>.38 and all(math.dist(p,q)>.7 for q in slots):slots.append(p)
            if len(slots)==task['maximum']:break
        if len(slots)<task['maximum']:raise ValueError('Insufficient service slots')
        task['work_positions']=slots;task['detection_points']=[center];task.pop('vision_targets',None);task['vision_radius_m']=1.2
        new.append(task)
        # Match the compact physical footprint in both routing and ground-truth grids.
        for arr in base_images.values():
            px=int((center[0]+10)/res);py=int((10-center[1])/res)
            cv2.circle(arr,(px,py),5 if kind=='small_debris' else 6,0,-1)
    cfg['tasks'].extend(new);cfg['starts'][0]=start;cfg['robot_goal_bounds']={'0':bounds};cfg['scenario_name']='mr20_saved_real_room'
    cfg['prior_excludes_incidents']=False
    cfg['robot_navigation_maps']={'0':'physical_truth.pgm'}
    cfg['robot_return_xy']={'0':start}
    cfg['physical_boundary_display_only']=True
    for name,arr in base_images.items():
        Image.fromarray(arr).save(dst/(name+'.pgm'));shutil.copy2(src/(name+'.yaml'),dst/(name+'.yaml'))
    physical=base_images['truth'].copy()
    physical[400-h:400,0:w]=np.where(room>240,254,0)
    for t in new:
        cx,cy=t['xy'];cv2.circle(physical,(int((cx+10)/res),int((10-cy)/res)),5 if t['kind']=='small_debris' else 6,0,-1)
    physical[:400-h,:]=0;physical[:,w:]=0
    Image.fromarray(physical).save(dst/'physical_truth.pgm')
    physical_meta=yaml.safe_load((dst/'truth.yaml').read_text());physical_meta.update(image='physical_truth.pgm',routing_cell_size=.05,routing_clearance_m=.265)
    (dst/'physical_truth.yaml').write_text(yaml.safe_dump(physical_meta))
    (dst/'city.wbt').write_text(text);(dst/'scenario.json').write_text(json.dumps(cfg,indent=2))
    mr=json.loads((src/'mixed_reality.json').read_text());mr.update(physical_bounds=bounds,physical_size_m=[w*res,h*res],physical_motion_enabled=False,physical_start_confirmed=False,region_status='saved real room; requires pose alignment before driving',display_anchor=[*start,math.pi/2]);mr.pop('local_bounds',None)
    (dst/'mixed_reality.json').write_text(json.dumps(mr,indent=2))
    grid=CityGrid(dst/'physical_truth.pgm');shared=CityGrid(dst/'truth.pgm');checks=[]
    for t in new:
        checks.append(dict(kind=t['kind'],positions=t['work_positions'],reachable=[math.isfinite(grid.distance(start,p)) for p in t['work_positions']],virtual_reachable=[math.isfinite(shared.distance(cfg['starts'][1],p)) for p in t['work_positions']]))
    if not all(all(t['reachable']) and all(t['virtual_reachable']) for t in checks):raise ValueError(checks)
    (dst/'build_report.json').write_text(json.dumps(dict(bounds=bounds,start=start,tasks=checks,removed_city_nodes=len(removed),real_driving_enabled=False),indent=2))
    # Side-by-side source, rectified map and merged city for visual inspection.
    panels=[]
    for label,img in [('Saved real map',Image.fromarray(original)),('Aligned, 1:1 scale',Image.fromarray(room)),('Merged 20m city',Image.fromarray(base_images['truth']))]:
        canvas=Image.new('RGB',(500,580),'#eeeeea');img=img.convert('RGB');ratio=min(470/img.width,520/img.height);img=img.resize((round(img.width*ratio),round(img.height*ratio)),Image.Resampling.NEAREST);canvas.paste(img,((500-img.width)//2,45));d=ImageDraw.Draw(canvas);d.text((15,15),label,fill='black');panels.append(canvas)
    preview=Image.new('RGB',(1500,580));
    for i,p in enumerate(panels):preview.paste(p,(500*i,0))
    preview.save(dst/'map_comparison.png')
    from .real_room_preview import draw_preview
    draw_preview(dst,cfg,room,grid,shared)
    print(json.dumps(dict(profile=str(dst),size_m=[w*res,h*res],rotation_deg=meta['rotation_image_deg'],tasks=checks)))
if __name__=='__main__':build()
