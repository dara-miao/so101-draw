"""Find the real pen tip and the sheet from a photo of the nine touch marks. Never opens the arm.

Written for the 2026-12-28 photo (out/calibration/2026-12-28-touch-marks.jpg). To redo it for a new photo, edit:
  px   the nine marks in photo pixels, in the order draw.py measure made them
  cmd  the nine "touch N: X mm" numbers it printed
  cor  the sheet's four corners in photo pixels (far left, far right, near right, near left), seen through the tape
  Job  the exact drawing and placement that was measured
Writes out/paper_fit.json, which draw.py --paper uses. The two 'held-out corner' lines are a check, not an input.
"""
import sys; sys.path[:0] = [__import__("os").path.dirname(__import__("os").path.dirname(__import__("os").path.abspath(__file__)))]
import numpy as np, draw, json
from so101_draw import kinematics as k
class R: pass
def least_squares(f,x,loss=None,f_scale=2.0):
    x=np.array(x,float); lam=1e-2; w=lambda r:(1/(1+(r/f_scale)**2)**.25 if loss else 1.0)
    cost=lambda r:(2*f_scale**2*(np.sqrt(1+(r/f_scale)**2)-1)).sum() if loss else (r**2).sum()
    r=f(x)
    for _ in range(300):
        J=np.stack([(f(x+np.eye(len(x))[i]*1e-4)-r)/1e-4 for i in range(len(x))],1); W=np.broadcast_to(w(r),r.shape); A=J*W[:,None]; b=r*W
        N=A.T@A; d=np.linalg.solve(N+lam*np.diag(np.diag(N)+1e-9),-A.T@b); n=f(x+d)
        if cost(n)<cost(r): x,r,lam=x+d,n,lam/3
        else: lam=min(lam*4,1e8)
    o=R(); o.x=x; return o
px=np.array([(870,248),(1202,100),(1685,136),(750,546),(1245,527),(1664,562),(763,818),(1140,912),(1540,889)],float)
cmd=[15.5,17.5,15,13,20.5,11,12,17,11]
cor=np.array([(481.3,25.3),(1854.5,49.2),(1870,1060),(417,991)]); pap=np.array([(0,210),(297,210),(297,0),(0,0)],float)
def H(a,b):
    M=[]
    for (x,y),(u,v) in zip(a,b): M+=[[x,y,1,0,0,0,-u*x,-u*y,-u],[0,0,0,x,y,1,-v*x,-v*y,-v]]
    h=np.linalg.svd(np.array(M))[2][-1].reshape(3,3); return lambda p:(lambda q:q[:,:2]/q[:,2:])(np.c_[p,np.ones(len(p))]@h.T)
real=H(cor,pap)(px); print('real marks mm from near-left corner (right, away)\n',real.round(1).tolist())
j=draw.Job('pearl-river-wide',None,-7.9,-9.5,1.75,None,True,9.9); p=j.page(np.zeros(5))
Q=[];W=[]
for (uv,_,_),c in zip(j.touches(),cmd): q,w=p.pose(uv,c); Q.append(q[0]);W.append(w[0,:2])
Q=np.array(Q);W=np.array(W)
base=k.TIP_IN_WRIST_MM.copy()
def tips(o):
    k.TIP_IN_WRIST_MM=base+o
    try: return k.tip_positions(Q)
    finally: k.TIP_IN_WRIST_MM=base
def res(x,full=False):
    t=tips(x[:3]); th=x[3]; r=np.array([np.sin(th),-np.cos(th)]); a=np.array([np.cos(th),np.sin(th)])
    d=t[:,:2]-x[4:6]; e=np.c_[d@r,d@a]-real
    A=np.c_[np.ones(9),t[:,:2]]; z=t[:,2]-A@np.linalg.lstsq(A,t[:,2],rcond=None)[0]
    return (e,z,t) if full else np.r_[e.ravel(),z]
def rigid(o): return least_squares(lambda y:res(np.r_[o,y]),[0.05,300,190]).x
for name,x in (('model tip',np.r_[0,0,0,rigid(np.zeros(3))]),('fitted tip',least_squares(res,np.r_[0,-20,0,0.05,300,190],loss='soft_l1',f_scale=2).x)):
    e,z,t=res(x,True); print(name,x.round(3).tolist(),'\n  xy miss mm',np.linalg.norm(e,axis=1).round(1).tolist(),' flatness',z.round(1).tolist(),' table z',t[:,2].round().tolist())
print('wrist sum',Q[:,1:4].sum(1).round(1).tolist(),'roll',Q[:,4].round(1).tolist())
np.savez('out/calibration/marks-latest.npz',Q=Q,real=real,W=W)
o=x[:3]; r=np.array([np.sin(x[3]),-np.cos(x[3])]); a=np.array([np.cos(x[3]),np.sin(x[3])])
def topaper(q):
    k.TIP_IN_WRIST_MM=base+o; t=k.tip_positions(q); k.TIP_IN_WRIST_MM=base; d=t[:2]-x[4:6]; return [round(float(d@r),1),round(float(d@a),1),round(float(t[2]),1)]
for n,tip in (('LEFT, true 0,0',(299.5,198.5,101.4)),('RIGHT, true 297,0',(309.8,-157.6,100.2))):
    s=np.array([-np.degrees(np.arctan2(tip[1],tip[0]-39)),-34.29,78.51,-16.7,80.31]); q=k.solve_tip(np.array(tip)[None],s)[0]; print('held-out corner',n,topaper(q))
win=H(cor,pap)(np.array([(548,85),(1810,107),(1803,998),(540,915)],float)); print('white window',win.round().tolist())
z0=float(t[:,2].mean()-np.mean(cmd)); hold=np.r_[0,Q[:,1:4].mean(0),Q[:,4].mean()]
json.dump(dict(tip=(base+o).round(2).tolist(),corner=x[4:6].round(2).tolist(),angle=float(np.degrees(x[3])),middle=[float((win[:,0].min()+win[:,0].max())/2),0.0],z0=z0,pose=hold.round(2).tolist(),window=win.round(1).tolist()),open('out/paper_fit.json','w'),indent=1); print(open('out/paper_fit.json').read())
