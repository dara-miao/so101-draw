"""Compare a photo of touch marks with the plan, and store the leftover stretch in out/paper_fit.json. No arm.

Written for out/calibration/2026-12-28-touch-marks-2.jpg. For a new photo edit a/b (known points, photo and sheet mm)
and new (the nine marks in order). The plan is computed without any stored stretch. Add --save to store it.
"""
import sys; sys.path[:0] = [__import__("os").path.dirname(__import__("os").path.dirname(__import__("os").path.abspath(__file__)))]
import json,numpy as np, draw
from PIL import Image
f=json.load(open('out/paper_fit.json')); old=np.load('out/calibration/2026-12-28-marks.npz')['real']
im=Image.open('out/calibration/2026-12-28-touch-marks-2.jpg').convert('RGB'); print(im.size); s=im.size[0]/2000
a=[(765,445),(1533,462),(1579,1003),(751,968),(967,539),(1168,457),(1458,479),(893,718),(1211,707),(904,898),(1159,957),(1416,935)]
b=[*f['window'],*old[[0,1,2,3,4,6,7,8]]]
M=[]
A=np.array(a,float); m,c=A.mean(0),A.std()
for (x,y),(u,v) in zip((A-m)/c,b): M+=[[x,y,1,0,0,0,-u*x,-u*y,-u],[0,0,0,x,y,1,-v*x,-v*y,-v]]
D=np.array(M); sc=np.linalg.norm(D,axis=0); h=(np.linalg.svd(D/sc)[2][-1]/sc).reshape(3,3)
g=lambda p:(lambda q:q[:,:2]/q[:,2:])(np.c_[(np.array(p,float)-m)/c,np.ones(len(p))]@h.T)
print('photo check on known points, mm off',np.linalg.norm(g(a)-b,axis=1).round(1).tolist())
new=[(919,519),(1150,537),(1411,557),(868,712),(1164,693),(1481,728),(852,875),(1182,914),(1508,898)]
draw.USE_BEND = False
j=draw.Job('pearl-river-wide',steady=True,paper=True); p=j.page(np.zeros(5)); t=np.radians(f['angle']); r=np.array([np.sin(t),-np.cos(t)]); aw=np.array([np.cos(t),np.sin(t)])
plan=np.array([[(q:=p.pose(u,0)[1][0,:2]-f['corner'])@r,q@aw] for u,_,_ in j.touches()]); got=g(new)
print('plan',plan.round().tolist()); print('got ',got.round().tolist()); print('off (right, away)',(got-plan).round(1).tolist(),'\ndist',np.linalg.norm(got-plan,axis=1).round(1).tolist())
print('streak 9 mm',np.linalg.norm(np.subtract(*g([(1511,884),(1505,913)]))).round(1)); print('touch6 alt',g([(1472,726)]).round().tolist())

bend = np.linalg.lstsq(draw.bend_terms(plan), got - plan, rcond=None)[0]
print("left over after the stretch, mm", np.linalg.norm(got - plan - draw.bend_terms(plan) @ bend, axis=1).round(1).tolist())
if "--save" in sys.argv:
    f["bend"] = bend.round(4).tolist(); draw.PAPER.write_text(json.dumps(f, indent=1)); print("saved")
