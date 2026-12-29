import json,glob,numpy as np
import so101_draw.kinematics as K
from control.write_page import *
np.set_printoptions(precision=2,suppress=True,linewidth=160)
sets={'write':(0,0),'test_m':(0,0),'practice_made':(0,0),'test_grok2':(50,10),'test_grok':(50,10)}
surf=tip_positions(load_grid(PROFILE)[0].reshape(-1,5)).reshape(3,3,3); grid=load_grid(PROFILE)
SHIFT_MM[:]=0; pg0=Page(np.zeros(5))
def joints(g,d):
    if d=='write':   # drawn before the rectangle fix: nearest point of the taught surface
        us=np.stack(np.meshgrid(np.linspace(0,1,101),np.linspace(0,1,101)),-1).reshape(-1,2)
        S=blend_grid(np.stack([surf]*2),np.c_[us,np.zeros(len(us))]); uv=us[np.argmin(((g[:,None,:2]-S[None,:,:2])**2).sum(2),1)]
    else: uv=((g[:,:2]-pg0.center)@np.linalg.inv(pg0.turn)+pg0.mid+np.array(sets[d]))/DEFAULT_PAGE_MM
    return solve_tip(g,blend_grid(grid,np.c_[np.clip(uv,0,1),np.zeros(len(uv))]))
D={}
for d in sets:
    for f in sorted(glob.glob(f'out/{d}/stroke-*.json')):
        s=json.load(open(f)); g=np.array(s['got'])[2:-2:3]; D[(d,f[-8:-5])]=(joints(g,d),g)
T0=K.TIP_IN_WRIST_MM.copy(); fk=K.tip_positions
def tips(q,p):
    K.TIP_IN_WRIST_MM=T0+p[3:6]; r=fk(q+np.array([0,p[0],p[1],p[2],0])); K.TIP_IN_WRIST_MM=T0; return r
use=[k for k in D if k[0]!='test_grok']   # that one was partly off the paper
Q=np.vstack([D[k][0] for k in use]); tq=grid[0].reshape(-1,5)
def res(p,full=False):
    z=tips(Q,p); A=np.c_[z[:,:2],np.ones(len(z))]; c=np.linalg.lstsq(A,z[:,2],rcond=None)[0]; r=z[:,2]-A@c
    return (r,c) if full else np.r_[np.sign(r)*np.minimum(abs(r),3)/1.0, np.sqrt(len(r))*.05*p/np.array([4,4,4,15,15,15])]
def fit(mask):
    p=np.zeros(6)
    for _ in range(40):
        r=res(p);J=np.array([(res(p+e)-r)/.02 for e in np.eye(6)*.02]).T[:,mask]
        p[mask]-=.7*np.linalg.lstsq(J,r,rcond=None)[0]
    return p
print('height scatter on flat paper now: rms %.2f mm, p95 %.2f'%(res(np.zeros(6),1)[0].std(),np.percentile(abs(res(np.zeros(6),1)[0]),95)))
out={}
for n,m in (('tip only',[0,0,0,1,1,1]),('joint zeros only',[1,1,1,0,0,0]),('both',[1]*6)):
    p=fit(np.array(m,bool)); r,c=res(p,1); out[n]=p.tolist()
    t=tips(tq,p); tr=t[:,2]-np.c_[t[:,:2],np.ones(9)]@c
    print('%-16s rms %.2f p95 %.2f | lift/elbow/wrist zero %s deg, tip %s mm | taught points off that plane %s'%(n,r.std(),np.percentile(abs(r),95),p[:3],p[3:],(tr-np.median(tr)).round(1)))
    for d in ('test_m','practice_made','test_grok2'):
        q=np.vstack([D[k][0] for k in D if k[0]==d]);a,b=fk(q)[:,:2],tips(q,p)[:,:2]
        M=np.linalg.lstsq(np.c_[a,np.ones(len(a))],b,rcond=None)[0][:2]; print('    %-14s true move per 1 mm believed: outward %s sideways %s'%(d,M[0],M[1]))
json.dump(out,open('out/tipfit.json','w'))
