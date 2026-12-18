"""Local display of a YOLO11 detector for the team's LED candle props."""
import ast,json,os,sys,time
from pathlib import Path
import cv2
import numpy as np

HERE=Path(__file__).resolve().parent
sys.path.append(str(Path.home()/'miniconda3/envs/dl_env/lib/python3.10/site-packages'))
sys.path.append(str(Path.home()/'.local/lib/python3.10/site-packages'))
import onnxruntime as ort

class Detector:
    def __init__(self):
        opt=ort.SessionOptions()
        opt.intra_op_num_threads=2
        opt.inter_op_num_threads=1
        opt.add_session_config_entry('session.intra_op.allow_spinning','0')
        cv2.setNumThreads(1)
        self.s=ort.InferenceSession(str(HERE/'candle.onnx'),sess_options=opt,providers=['CPUExecutionProvider'])
        names=ast.literal_eval(self.s.get_modelmeta().custom_metadata_map['names'])
        assert names[1]=='candle_lit' and names[2]=='candle_unlit'
        self.key=self.s.get_inputs()[0].name

    def detect(self,img):
        # The camera streams are 640x480. Keep aspect ratio for other inputs.
        h,w=img.shape[:2]
        k=min(640/w,480/h)
        x,y=round(w*k),round(h*k)
        padded=np.full((480,640,3),114,np.uint8)
        padded[(480-y)//2:(480-y)//2+y,(640-x)//2:(640-x)//2+x]=cv2.resize(img,(x,y))
        blob=cv2.dnn.blobFromImage(padded,1/255.,swapRB=True)
        out=self.s.run(None,{self.key:blob})[0][0].T
        scores=out[:,4:].max(1)
        boxes=[]; dets=[]
        for i in np.flatnonzero(scores>=.25):
            c=int(out[i,4:].argmax())
            if c==0:continue
            cx,cy,bw,bh=out[i,:4]
            box=[int(cx-bw/2),int(cy-bh/2),int(bw),int(bh)]
            boxes.append(box)
            dets.append(dict(label='candle_lit' if c==1 else 'candle_unlit',
                             score=round(float(scores[i]),4),xywh=box))
        keep=cv2.dnn.NMSBoxes(boxes,[d['score'] for d in dets],.25,.45)
        return padded,[dets[int(i)] for i in np.asarray(keep).flatten()]

if __name__=='__main__':
    net=Detector()
    for f in sys.argv[1:]:
        t=time.monotonic()
        _,d=net.detect(cv2.imread(f))
        print(Path(f).name,round(time.monotonic()-t,3),d,flush=True)
