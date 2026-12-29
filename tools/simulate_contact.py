import sys,importlib.util,types,json,numpy as np
sys.path.insert(0,'.')
from drawings.block_text import layout
from so101_draw.planner import DEFAULT_PAGE_MM
def load(p):
    sp=importlib.util.spec_from_file_location('w'+str(abs(hash(p))),p);m=importlib.util.module_from_spec(sp);sp.loader.exec_module(m);return m
INK=[]
def run(mod,strokes,stick,gain,seed=0,measured=False):
    rng=np.random.default_rng(seed); st={'m':None,'g':None,'mv':np.zeros(5,bool)}
    sag=np.array([0,1.1,.85,.4,0]); brk=np.array([stick,.7,.7,.4,.1]); brk=brk*np.array([16,28,24,16,16])/(gain if np.ndim(gain) else np.array([gain,28,24,16,16])); T=360/4095
    def tick():
        e=st['g']+sag-st['m']; b=brk*rng.uniform(.8,1.2,5)
        st['mv']=np.where(st['mv'],abs(e)>.45*b,abs(e)>b)
        st['m']=st['m']+np.where(st['mv'],(e-.4*b*np.sign(e))*.3,0)
        if 'pap' in st:
            p=st['fk'](st['m']); low=st['pap'](p)-p[2]
            if low>0:
                st['m'][1]-=.9*low/6.2; st['mv'][1]=False
                q=st['fk'](st['m'])[:2]
                if st['nib'] is None: st['nib']=q.copy()
                d=q-st['nib'];n=np.linalg.norm(d); R0=1.0
                if n>R0: st['nib']=st['nib']+d*(n-R0)/n
                st['ink'].append(st['nib'].copy())
            else: st['nib']=None
    def send(bus,q):
        st['g']=np.round(np.array(q)/T)*T
        if st['m'] is None: st['m']=st['g']+sag
        tick();tick()
    mod.send=send; mod.read_joints=lambda b,*a:np.round(st['m']/T)*T; mod.guard=lambda *a:None
    mod.time=types.SimpleNamespace(sleep=lambda s:None,time=lambda:0)
    def move(b,a,e,sp=8):
        for q in np.linspace(a,e,25): send(b,q)
        for _ in range(10): tick()
    mod.move=move
    pg=mod.Page(np.array([15.,0,0,0,0])); here=pg.pose(strokes[0][0],16)[0][0]; R=[]
    st['fk']=mod.tip_positions; st['nib']=None; st['ink']=[]
    al=np.vstack([mod.dense(s) for s in strokes]); wx=pg.pose(al,0)[1]; ph=rng.uniform(0,6.28)
    st['pap']=lambda p:(lambda i:wx[i,2]+15-2.5-11.5+1.0*np.sin(al[i,0]*9+ph))(np.argmin(((wx[:,:2]-p[:2])**2).sum(1)))
    if measured:  # paper height as the real probe finds it: contact shows once the pen is held 2.5 mm above free sag
        hz=mod.tip_positions(pg.pose(al,0)[0]+sag)[:,2]+2.5
        st['pap']=lambda p:(lambda i:hz[i]+1.0*np.sin(al[i,0]*9+ph))(np.argmin(((wx[:,:2]-p[:2])**2).sum(1)))
    send(None,here)
    for s in strokes:
        st['ink']=[]; w,g,here=mod.draw_stroke(None,pg,s,here); K=np.array(st['ink']) if st['ink'] else np.full((1,2),1e3); INK.append((w,K)); w2=pg.pose(mod.dense(s),0)[1][:,:2]; cov=(np.sqrt(((w2[:,None]-K[None])**2).sum(2)).min(1)<1.5).mean(); lk=np.sqrt(((w2[:,None]-K[None])**2).sum(2)).min(0).mean(); c=mod.cross_track(w,g); d=np.linalg.norm(np.diff(g[:,:2],axis=0),axis=1)
        R.append((c.mean(),np.percentile(c,95),c.max(),(d<.05).mean(),d.max(),len(g),cov,lk))
    return np.array(R)

if __name__=='__main__':
    S=[s/DEFAULT_PAGE_MM for _,s in layout('GROK/OK')[0]][:7]
    print('version  stick | line covered by ink | ink off line mm | steps')
    for n,f,g in (('made-era','control/write_page_v1.py',16),('GROK-era','experiments/write_page_v2_light.py',24),('new','control/write_page.py',24)):
        for st in (.8,1.2):
            m=load(f); INK.clear(); a=run(m,S,st,g,1); print('%-9s %.1f | %3.0f%% (worst stroke %3.0f%%) | %.2f | %d'%(n,st,100*a[:,6].mean(),100*a[:,6].min(),a[:,7].mean(),a[:,5].sum()))
