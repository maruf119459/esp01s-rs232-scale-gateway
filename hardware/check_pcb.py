"""Re-read the written Gerber and drill files, rasterise them and check nets, clearance and keep-out; draw a preview."""
import re, sys, csv, glob
import numpy as np
from PIL import Image, ImageDraw
from scipy import ndimage as nd
D=sys.argv[1]; S=40; W,H=48,36
def render(fn):
    im=Image.new('L',(W*S+1,H*S+1)); d=ImageDraw.Draw(im); ap={}; cur=None; pos=(0,0); reg=None; dark=1
    X=lambda x,y:(x*S,(H-y)*S)
    for l in open(fn):
        l=l.strip()
        if m:=re.match(r'%ADD(\d+)([CR]),([\d.]+)',l): ap[int(m[1])]=(m[2],float(m[3]))
        elif l.startswith('%LP'): dark=l[3]=='D'
        elif l=='G36*': reg=[]
        elif l=='G37*': d.polygon([X(*p) for p in reg],fill=255*dark); reg=None
        elif m:=re.match(r'D(\d+)\*$',l): cur=ap[int(m[1])]
        elif m:=re.match(r'X(-?\d+)Y(-?\d+)D0([123])\*',l):
            p=(int(m[1])/1e6,int(m[2])/1e6)
            if reg is not None: reg.append(p)
            elif m[3]=='1':
                r=cur[1]/2*S; a,b=X(*pos),X(*p); n=np.hypot(b[0]-a[0],b[1]-a[1])
                if n: u=((a[1]-b[1])/n*r,(b[0]-a[0])/n*r); d.polygon([(a[0]+u[0],a[1]+u[1]),(b[0]+u[0],b[1]+u[1]),(b[0]-u[0],b[1]-u[1]),(a[0]-u[0],a[1]-u[1])],fill=255*dark)
                for c in(a,b): d.ellipse([c[0]-r,c[1]-r,c[0]+r,c[1]+r],fill=255*dark)
            elif m[3]=='3':
                r=cur[1]/2*S; c=X(*p); (d.rectangle if cur[0]=='R' else d.ellipse)([c[0]-r,c[1]-r,c[0]+r,c[1]+r],fill=255*dark)
            pos=p
    return np.array(im)>127
g=lambda e:glob.glob(f'{D}/*.{e}')[0]
top,bot=render(g('GTL')),render(g('GBL'))
nl=list(csv.DictReader(open(f'{D}/../netlist.csv')))
def clean(m):                                  # drop raster specks below 0.01 mm2 (1-2 pixels at the cusps of clearances)
    l,n=nd.label(m); a=np.bincount(l.ravel()); return m&(a[l]>=.01*S*S)
top,bot=clean(top),clean(bot)
lt,nt=nd.label(top); lb,nb=nd.label(bot); par=list(range(nt+nb+2))
def fnd(a):
    while par[a]!=a: a=par[a]
    return a
px=[(int((H-float(r['y_mm']))*S),int(float(r['x_mm'])*S)) for r in nl]
for y,x in px: par[fnd(lt[y,x])]=fnd(nt+lb[y,x])
nets={}; ok=True
for r,(y,x) in zip(nl,px): nets.setdefault(r['net'],set()).add(fnd(lt[y,x]))
for n,s in nets.items(): print(f'{n:7s}','connected' if len(s)==1 else f'OPEN ({len(s)} pieces)'); ok&=len(s)==1
roots=[next(iter(s)) for s in nets.values()]; short=len(set(roots))!=len(roots); print('shorts:',short); ok&=not short
def clr(lab,off,n,name):
    root=np.array([-1]+[fnd(off+i) for i in range(1,n+1)]); r=root[lab]; m=9
    for t in set(root[1:]): 
        a=r==t; o=(r!=t)&(r>=0)
        if o.any(): m=min(m,nd.distance_transform_edt(~a)[o].min()/S)
    print(name,'minimum clearance between different nets: %.2f mm'%m); return m
ok&=clr(lt,0,nt,'top')>=.2; ok&=clr(lb,nt,nb,'bottom')>=.2
isl=[i for i in range(1,nb+1) if fnd(nt+i) not in roots]; print('isolated bottom copper pieces:',[((lb==i).sum()/S/S,[round(v/S,1) for v in nd.center_of_mass(lb==i)]) for i in isl]); ok&=not isl
k=(slice(0,8*S-2),slice(29*S+2,None)); kc=top[k].any() or bot[k].any(); print('copper under antenna:',kc); ok&=not kc
print('RESULT:','PASS' if ok else 'FAIL')
silk=render(g('GTO'))
def view(cop,sk,mir):
    im=np.full(cop.shape+(3,),255,np.uint8); im[cop]=(178,178,178); 
    for r,(y,x) in zip(nl,px):
        yy,xx=np.ogrid[:cop.shape[0],:cop.shape[1]]; q=(yy-y)**2+(xx-x)**2; im[(q<(.85*S)**2)]=(95,95,95); im[q<(.45*S)**2]=255
    for y,x in((33,3),(33,45),(3,3)): yy,xx=np.ogrid[:cop.shape[0],:cop.shape[1]]; q=(yy-y*S)**2+(xx-x*S)**2; im[(q<(1.1*S)**2)&(q>(1.0*S)**2)]=0; im[q<=(1.0*S)**2]=255
    if sk is not None: im[sk]=0
    b=5; im[:b]=0; im[-b:]=0; im[:,:b]=0; im[:,-b:]=0
    return im[:,::-1] if mir else im
a,b=view(top,silk,0),view(bot,None,1); gap=np.full((a.shape[0],80,3),255,np.uint8)
im=Image.fromarray(np.hstack([a,gap,b])); im.save(f'{D}/../pcb_preview.png',dpi=(600,600)); print(im.size); sys.exit(not ok)
