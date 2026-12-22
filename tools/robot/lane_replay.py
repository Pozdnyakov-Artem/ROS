"""Последовательный прогон детектора с hint, как на роботе: лист кадров с маской и целью."""
import sys,glob,os,re
T=os.path.join(os.path.dirname(os.path.abspath(__file__)),'../../')
sys.path[:0]=[T+'tools/calib',T+'src/lane_controller',T+'src/robocar_mission']
import cv2,numpy as np,stack
from lane_controller.detector import detect
src,out,a,b,step=sys.argv[1],sys.argv[2],*map(float,sys.argv[3:6]); C=stack.configs([T+'src/robocar_bringup/config/robocar.yaml']+sys.argv[6:])['lane']
F=[(float(re.search(r'f_([\d.]+)\.jpg',f)[1]),f) for f in sorted(glob.glob(src+'/f_*.jpg'))]; hint=None; L=[]; nxt=a; st=[]; lost=0
for s,f in F:
    if not a-1.5<=s<=b: continue
    im=cv2.imread(f); r=detect(im,C,hint)
    if r.error is not None: hint=r.angle; lost=0
    else:
        lost+=1
        if lost>4: hint=None
    if s<a: continue
    st.append((s,r.mode if r.error is not None else 'LOST',r.error))
    if s>=nxt:
        nxt+=step; v=im.copy()
        for x0,y0,x1,y1 in r.pairs: cv2.circle(v,(x0,y0),6,(0,215,255),-1); cv2.circle(v,(x1,y1),6,(255,0,255),-1)
        if r.center is not None: cv2.circle(v,(round(r.center[0]),r.center[1]),13,(0,255,0),4)
        cv2.rectangle(v,(0,0),(640,46),(0,0,0),-1); cv2.putText(v,f'{s:.1f}s '+('LOST' if r.error is None else f'{r.mode} e{r.error:+.2f}'),(6,35),0,1.2,(0,255,0) if r.error is not None else (0,0,255),3)
        m=np.zeros_like(im); m[r.white==128]=(90,90,90); m[r.white==255]=(255,255,255); m[r.yellow>0]=(0,215,255); L.append(np.vstack((cv2.resize(v,(320,240)),cv2.resize(m[150:],(320,165)))))
import collections; print(collections.Counter(x[1] for x in st),len(L))
while len(L)%6: L.append(np.zeros_like(L[0]))
cv2.imwrite(out,np.vstack([np.hstack(L[k:k+6]) for k in range(0,len(L),6)]),[1,85])
