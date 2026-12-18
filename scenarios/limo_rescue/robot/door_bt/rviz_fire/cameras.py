"""Cameras, isolated CPU inference, ROS display topics. No command publishers."""
from array import array
import signal
import json
import sys
import threading
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image,CompressedImage
from std_msgs.msg import String
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from monitor_stream import get_status

frames={}
results={}
running=threading.Event()
running.set()
def store(key,img):
    if img is not None:frames[key]=(time.monotonic(),img)

def front():
    # Prefer a running ROS camera. Use the Dabai UVC RGB device directly otherwise.
    time.sleep(1.5)
    while running.is_set():
        if time.monotonic()-frames.get('front',(0,None))[0]<1.0:
            time.sleep(.7)
            continue
        dev=next((p for p in Path('/dev/v4l/by-id').glob('*Dabai*video-index0')),None)
        if dev is None:
            time.sleep(2)
            continue
        cap=cv2.VideoCapture(str(dev),cv2.CAP_V4L2)
        try:
            if cap.isOpened():
                cap.set(cv2.CAP_PROP_FRAME_WIDTH,640)
                cap.set(cv2.CAP_PROP_FRAME_HEIGHT,480)
                cap.set(cv2.CAP_PROP_BUFFERSIZE,1)
                while running.is_set():
                    ok,img=cap.read()
                    if not ok:break
                    store('front',img)
        finally:cap.release()
        time.sleep(2)

def annotate(img,dets,key):
    out=img.copy()
    for d in dets:
        x,y,w,h=d['xywh']
        lit=d['label']=='candle_lit'
        color=(35,70,255) if lit else (240,190,10)
        cv2.rectangle(out,(x,y),(x+w,y+h),color,3)
        cv2.putText(out,('LIT' if lit else 'UNLIT')+f" {d['score']:.0%}",
                    (max(3,min(x,445)),max(23,y-6)),0,.69,color,2,cv2.LINE_AA)
    return out

def inference(keys):
    from detect import Detector
    net=Detector()
    while running.is_set():
        for key in keys:
            data=frames.get(key)
            if not data or time.monotonic()-data[0]>1 or data[0]<=results.get(key,(0,))[0]:
                time.sleep(.05)
                continue
            img,dets=net.detect(data[1])
            results[key]=(data[0],annotate(img,dets,key),dets)
            time.sleep(.06)

def main(run,keys):
    raw = "--raw" in keys
    keys = [k for k in keys if k != "--raw"]
    rclpy.init(args=[])
    signal.signal(signal.SIGTERM,lambda *_:running.clear())
    signal.signal(signal.SIGINT,lambda *_:running.clear())
    n=rclpy.create_node('door_prop_yolo',enable_rosout=False)
    pub=n.create_publisher(Image,'/door_view/yolo_image',1)
    events=None if raw else n.create_publisher(String,'/door_view/fire',1)
    if 'front' in keys:
        def receive(m):
            age=(n.get_clock().now().nanoseconds-m.header.stamp.sec*10**9-m.header.stamp.nanosec)*1e-9
            if not -.05<=age<=.35:return
            image=cv2.imdecode(np.frombuffer(m.data,np.uint8),1)
            if image is not None:frames['front']=(time.monotonic()-max(age,0),image)
        n.create_subscription(CompressedImage,'/camera/color/image_raw/compressed',receive,qos_profile_sensor_data)
        reader=threading.Thread(target=front,daemon=True)
        reader.start()
    worker=threading.Thread(target=inference,args=(keys,),daemon=True)
    if not raw:worker.start()
    last=None
    last_report=next_t=0
    while running.is_set() and rclpy.ok():
        rclpy.spin_once(n,timeout_sec=.04)
        now=time.monotonic()
        if now<next_t:continue
        next_t=now+.25
        bt=get_status()
        if not bt or bt['run']!=run:break
        rows=[]; meta={}
        for k in keys:
            if raw:
                stamp,im=frames.get(k,(0,None))
                rows.append(cv2.resize(im,(640,480)) if im is not None and now-stamp<2
                            else np.full((480,640,3),30,np.uint8))
                continue
            stamp,im,dets=results.get(k,(0,None,[]))
            age=now-stamp
            online=bool(im is not None and age<2 and worker.is_alive())
            if not online:
                im=np.full((480,640,3),30,np.uint8)
                dets=[]
            lit=any(t['label']=='candle_lit' for t in dets)
            meta[k]=dict(run=run,frame_s=stamp,available=online,lit=lit if online else None,age_s=round(age,2) if stamp else None,detections=dets)
            label=('LIT DETECTED' if lit else 'UNLIT' if dets else 'NO DETECTION') if online else 'NO FRESH INPUT'
            banner=np.full((48,640,3),(35,26,18),np.uint8)
            cv2.putText(banner,k.upper()+'   /   '+label,(14,32),0,.8,(70,110,255) if lit else (225,230,235),2,cv2.LINE_AA)
            rows.extend([banner,im])
        if not raw:
            message=json.dumps(meta)
            events.publish(String(data=message))
            state=[(k,v['lit'],len(v['detections'])) for k,v in meta.items()]
            if state!=last or now-last_report>=5:
                print(message,flush=True);last=state;last_report=now
        img=np.vstack(rows)
        m=Image()
        m.header.stamp=n.get_clock().now().to_msg()
        m.encoding='bgr8';m.height,m.width=img.shape[:2];m.step=m.width*3
        m.data=array('B',img.tobytes())
        pub.publish(m)
    running.clear()
    if not raw:worker.join(timeout=1)
    if "front" in keys:reader.join(timeout=1)
    n.destroy_node()
    if rclpy.ok():rclpy.shutdown()

if __name__=='__main__':
    main(sys.argv[1],sys.argv[2:])
