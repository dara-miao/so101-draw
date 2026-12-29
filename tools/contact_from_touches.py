import json,numpy as np,draw
j=draw.Job('pearl-river-wide',steady=True,paper=True); co=np.array(json.load(open(j.out/'heights.json'))['coef']); U=np.array([u for u,_,_ in j.touches()]); B=draw.pen.basis(U)
first=[]
for n in range(1,10):
    R=json.load(open(j.out/f'touch-{n}.json')); c=np.array([r['cmd'] for r in R]); z=np.array([r['z'] for r in R]); L=np.array([r['load'] for r in R]); lag=z-c
    best=None
    for k in range(len(c)-22,len(c)-1):          # straight sag line in the air, then a bend where the paper pushes back
        a=slice(max(0,k-25),k); p=np.polyfit(c[a],lag[a],1); res=lag-np.polyval(p,c)
        x=np.r_[c[a.start:]]; A=np.c_[np.ones(len(x)),x,np.maximum(0,c[k]-x)]; y=lag[a.start:]; m,rr,*_=np.linalg.lstsq(A,y,rcond=None); e=((y-A@m)**2).sum()
        if best is None or e<best[0]: best=(e,k,m)
    e,k,m=best; first.append(c[k]); f=B[n-1]@co
    print(f'touch {n}: first contact {c[k]:.1f}, detected {c[-1]:.1f}, fit {f:.1f}, drawing at {f-2:.1f} = {c[k]-f+2:.1f} mm of push; gives way {m[2]:.2f} mm/mm; load lift/elbow/wrist air {L[k-6:k-1,1:4].mean(0).round()} end {L[-1,1:4]}')
first=np.array(first)
for t in (3,4,5):
    q=np.linalg.lstsq(B[:,:t],first,rcond=None)[0]; print(t,'terms: contact fit miss',(first-B[:,:t]@q).round(1).tolist())
