import json,numpy as np,draw,sys
from PIL import Image,ImageDraw
SC=sys.argv[1]; f=json.load(open('out/paper_fit.json')); t=np.radians(f['angle']); r=np.array([np.sin(t),-np.cos(t)]); aw=np.array([np.cos(t),np.sin(t)]); B=np.array(f['bend'])
def ink(xy): d=np.asarray(xy)[:,:2]-f['corner']; c=np.c_[d@r,d@aw]; return c+draw.bend_terms(c)@B
im=Image.open('out/calibration/2026-12-28-boat-close.jpg').convert('RGB'); s=im.size[0]/1125; print(im.size)
px=np.array([(303,646),(241,692),(273,776),(553,858),(195,1092),(828,970),(803,1096),(490,1395),(535,1504)],float)
mm=np.array([(287.6,197.1),(261.6,190.2),(242,160),(256.8,99),(170.4,103.5),(263,43),(231.7,31),(159,36),(150.5,22.9)])
def hom(a,b):
    ma,ca,mb,cb=a.mean(0),a.std(),b.mean(0),b.std(); A=(a-ma)/ca; C=(b-mb)/cb; M=[]
    for (x,y),(u,v) in zip(A,C): M+=[[x,y,1,0,0,0,-u*x,-u*y,-u],[0,0,0,x,y,1,-v*x,-v*y,-v]]
    h=np.linalg.svd(np.array(M))[2][-1].reshape(3,3)
    return lambda p:(lambda q:q[:,:2]/q[:,2:]*cb+mb)(np.c_[(np.asarray(p,float)-ma)/ca,np.ones(len(p))]@h.T)
H=hom(px,mm); G=hom(mm,px); print('known points off mm',np.linalg.norm(H(px)-mm,axis=1).round(1).tolist())
# straight-down view of the boat, 14 px per mm, from the photo
x0,x1,y0,y1=195,250,25,80; k=16; yy,xx=np.mgrid[0:(y1-y0)*k,0:(x1-x0)*k]; q=G(np.c_[(x0+xx/k).ravel(),(y1-yy/k).ravel()])*s; a=np.asarray(im)
qi=q.round().astype(int).clip(0,[im.size[0]-1,im.size[1]-1]); flat=Image.fromarray(a[qi[:,1],qi[:,0]].reshape(*xx.shape,3)); o=flat.copy(); d=ImageDraw.Draw(o)
for i in range(5):
    L=json.load(open(f'out/draw/pearl-river-wide/stroke-{i:03d}.json')); w,g=np.array(L['want']),np.array(L['got'])
    if i==0: print('columns',w.shape,g.shape,w[0].round(1),g[0].round(1))
    for pts,c in ((ink(w),'blue'),(ink(g),'red')):
        z=[((x-x0)*k,(y1-y)*k) for x,y in pts]; d.line(z,fill=c,width=2); 
        if c=='red': d.ellipse((z[0][0]-6,z[0][1]-6,z[0][0]+6,z[0][1]+6),outline='green',width=3)
    print(i,'start',ink(w)[0].round(1),'end',ink(w)[-1].round(1),'measured z: start',g[:5,2].round(1).tolist(),'range',g[:,2].min().round(1),g[:,2].max().round(1),'expected about',w[0,2].round(1))
c=Image.new('RGB',(2*flat.size[0]+20,flat.size[1])); c.paste(flat,(0,0)); c.paste(o,(flat.size[0]+20,0)); c.save(SC+'/boat.png')
