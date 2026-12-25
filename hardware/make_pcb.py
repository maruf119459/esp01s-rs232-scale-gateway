"""Corrected ESP-01S scale gateway PCB: places parts, routes, writes Gerber/Excellon.
Check the written files with check_pcb.py."""
import heapq, os, sys
import numpy as np
from matplotlib.textpath import TextPath
from matplotlib.font_manager import FontProperties
W,H=48.0,36.0; G=0.25; CL=0.3; OUT=sys.argv[1] if len(sys.argv)>1 else 'gerber'; os.makedirs(OUT,exist_ok=True)
KEEP=(29.0,28.0,W,H)                      # no copper under the antenna
HOLES=[(3,3),(45,3),(3,33)]               # M2, unplated 2.2 mm
P=[]                                      # ref,pin,net,x,y,pad dia,drill,square
def part(ref,pins,x,y,d,h):
    for i,(n,net,dx,dy) in enumerate(pins): P.append((ref,n,net,x+dx,y+dy,d,h,i==0))
e=2.54
part('U1',[(i+1,n,(i%4-1.5)*e,e/2 if i<4 else -e/2) for i,n in enumerate(['GND','GPIO2','GPIO0','ESP_RX','ESP_TX','3V3','RST','3V3'])],37,14,1.7,1.0)
part('J1',[(1,'5V',0,0),(2,'GND',0,-e)],4,28,1.7,1.0)
part('J2',[(1,'GND',0,0),(2,'3V3',e,0),(3,'5V',2*e,0)],9.5,31.5,1.7,1.0)
part('J3',[(1,'3V3',0,0),(2,'ESP_RX',0,-e),(3,'ESP_TX',0,-2*e),(4,'GND',0,-3*e)],4,19,1.7,1.0)
part('C1',[(1,'3V3',-2.5,0),(2,'GND',2.5,0)],21,25,1.9,0.9)
part('C2',[(1,'3V3',-2.54,0),(2,'GND',2.54,0)],21,17,1.6,0.8)
part('R2',[(1,'3V3',-5.08,0),(2,'RST',5.08,0)],21,12.5,1.6,0.8)
part('R1',[(1,'3V3',-5.08,0),(2,'GPIO0',5.08,0)],21,8.5,1.6,0.8)
part('SW1',[(1,'GPIO0',2.5,0),(2,'GND',-2.5,0)],21,3.5,1.9,1.1)
nx,ny=int(W/G)+1,int(H/G)+1
X,Y=np.meshgrid(np.arange(nx)*G,np.arange(ny)*G,indexing='ij')
def segd(a,b):
    d=np.array(b)-a; t=np.clip(((X-a[0])*d[0]+(Y-a[1])*d[1])/max(d@d,1e-9),0,1); return np.hypot(X-a[0]-t*d[0],Y-a[1]-t*d[1])
T=[]                                      # net,layer,(x,y),(x,y),width
def route(net,w):
    block=[]
    for L in(0,1):
        b=(X<0.5+w/2)|(X>W-0.5-w/2)|(Y<0.5+w/2)|(Y>H-0.5-w/2)
        b|=(X>KEEP[0]-w/2)&(Y>KEEP[1]-w/2)
        for x,y in HOLES: b|=np.hypot(X-x,Y-y)<1.1+0.4+w/2
        for q in P:
            if q[2]!=net: b|=(np.maximum(abs(X-q[3]),abs(Y-q[4])) if q[7] else np.hypot(X-q[3],Y-q[4]))<q[5]/2+CL+w/2
        for n,l,a,c,ww in T:
            if n!=net and l==L: b|=segd(a,c)<ww/2+CL+w/2
        block.append(b)
    pads=[(round(q[3]/G),round(q[4]/G),q) for q in P if q[2]==net]
    tree={(i,j,L) for i,j,_ in pads[:1] for L in(0,1)}; todo=pads[1:]
    padset={(i,j) for i,j,_ in pads}
    while todo:
        dist={s:0 for s in tree}; prev={}; h=[(0,s) for s in tree]; heapq.heapify(h); goal={(i,j):q for i,j,q in todo}; hit=None
        while h:
            c,s=heapq.heappop(h)
            if c>dist[s]: continue
            if s[:2] in goal: hit=s; break
            i,j,L=s
            for di,dj in((1,0),(-1,0),(0,1),(0,-1),(1,1),(1,-1),(-1,1),(-1,-1)):
                a=(i+di,j+dj,L)
                if not(0<=a[0]<nx and 0<=a[1]<ny) or block[L][a[0],a[1]]: continue
                c2=c+(1.414 if di and dj else 1)*(1 if L==0 else 3)
                if s in prev:
                    p=prev[s]
                    if p[2]==L and (i-p[0],j-p[1])!=(di,dj): c2+=1.5
                if c2<dist.get(a,1e9): dist[a]=c2; prev[a]=s; heapq.heappush(h,(c2,a))
            if (i,j) in padset:
                a=(i,j,1-L)
                if c<dist.get(a,1e9): dist[a]=c; prev[a]=s; heapq.heappush(h,(c,a))
        if not hit: raise SystemExit('unrouted '+net)
        path=[hit]
        while path[-1] in prev: path.append(prev[path[-1]])
        tree|=set(path); tree|={(hit[0],hit[1],0),(hit[0],hit[1],1)}
        k=0
        while k<len(path)-1:
            a,b=path[k],path[k+1]
            if a[2]!=b[2]: k+=1; continue
            d=(b[0]-a[0],b[1]-a[1]); m=k+1
            while m<len(path)-1 and path[m+1][2]==a[2] and (path[m+1][0]-path[m][0],path[m+1][1]-path[m][1])==d: m+=1
            T.append((net,a[2],(a[0]*G,a[1]*G),(path[m][0]*G,path[m][1]*G),w)); k=m
        todo=[t for t in todo if t[:2]!=hit[:2]]
    # short stubs from grid points to exact pad centres
    for i,j,q in pads:
        for L in(0,1):
            if any(t[0]==net and t[1]==L and (i*G,j*G) in(t[2],t[3]) for t in T): T.append((net,L,(i*G,j*G),(q[3],q[4]),w))
for n,w in(('ESP_RX',.3),('ESP_TX',.3),('GPIO0',.3),('RST',.3),('5V',.8),('3V3',.7)): route(n,w)
print('tracks',len(T),'bottom',sum(t[1] for t in T))
# ---------- output ----------
f=lambda v:str(int(round(v*1e6)))
class Ger:
    def __init__(s,fn,func): s.a={}; s.b=[]; s.fn=fn; s.func=func
    def ap(s,k):
        d=s.a.setdefault(k,10+len(s.a)); s.b.append(f'D{d}*')
    def pol(s,dark): s.b.append('%LP'+('D' if dark else 'C')+'*%')
    def flash(s,x,y,k): s.ap(k); s.b.append(f'X{f(x)}Y{f(y)}D03*')
    def line(s,a,c,w): s.ap(('C',w)); s.b+= [f'X{f(a[0])}Y{f(a[1])}D02*',f'X{f(c[0])}Y{f(c[1])}D01*']
    def poly(s,pts):
        s.b+=['G36*',f'X{f(pts[0][0])}Y{f(pts[0][1])}D02*']+[f'X{f(x)}Y{f(y)}D01*' for x,y in list(pts[1:])+[pts[0]]]+['G37*']
    def save(s):
        h=['%TF.GenerationSoftware,make_pcb.py*%',f'%TF.FileFunction,{s.func}*%','%FSLAX46Y46*%','%MOMM*%','G01*']
        for (t,v),d in s.a.items(): h.append(f'%ADD{d}C,{v:.4f}*%' if t=='C' else f'%ADD{d}R,{v:.4f}X{v:.4f}*%')
        open(os.path.join(OUT,s.fn),'w').write('\n'.join(h+s.b+['M02*'])+'\n')
rect=lambda a,b,c,d:[(a,b),(c,b),(c,d),(a,d)]
N='ESP01S_Scale_Bridge'
def pads(g,grow=0,which=lambda q:True):
    for q in P:
        if which(q): g.flash(q[3],q[4],('R' if q[7] else 'C',q[5]+2*grow))
g=Ger(N+'.GTL','Copper,L1,Top'); pads(g); [g.line(t[2],t[3],t[4]) for t in T if t[1]==0]; g.save()
g=Ger(N+'.GBL','Copper,L2,Bot'); g.poly(rect(.5,.5,W-.5,H-.5)); g.pol(0); g.poly(rect(*KEEP))
for x,y in HOLES: g.flash(x,y,('C',3.0))
gnd=lambda q:q[2]=='GND'
pads(g,CL,gnd); g.pol(1)
for q in filter(gnd,P):
    r=q[5]/2+CL+.2
    g.line((q[3]-r,q[4]),(q[3]+r,q[4]),.5); g.line((q[3],q[4]-r),(q[3],q[4]+r),.5)
g.pol(0); pads(g,CL,lambda q:not gnd(q)); [g.line(t[2],t[3],t[4]+2*CL) for t in T if t[1]==1]
g.pol(1); pads(g); [g.line(t[2],t[3],t[4]) for t in T if t[1]==1]; g.save()
for ext,fn in(('GTS','Soldermask,Top'),('GBS','Soldermask,Bot')): g=Ger(N+'.'+ext,fn); pads(g,.05); [g.flash(x,y,('C',2.4)) for x,y in HOLES]; g.save()
g=Ger(N+'.GKO','Profile,NP'); r=rect(0,0,W,H); [g.line(r[i],r[(i+1)%4],.1) for i in range(4)]; g.save()
s=Ger(N+'.GTO','Legend,Top'); FP=FontProperties(family='DejaVu Sans',weight='bold')
def text(x,y,t,h=1.3,ha='c'):
    tp=TextPath((0,0),t,size=h/0.73,prop=FP); b=tp.get_extents(); ox=x-(b.x0+b.width/2 if ha=='c' else b.x0 if ha=='l' else b.x1); oy=y-h/2
    ps=[p[:-1]+(ox,oy) for p in tp.to_polygons() if len(p)>3]
    ar=lambda p:np.sum(p[:,0]*np.roll(p[:,1],-1)-p[:,1]*np.roll(p[:,0],-1))/2
    sg=np.sign(ar(max(ps,key=lambda p:abs(ar(p)))))
    for p in sorted(ps,key=lambda p:-abs(ar(p))): s.pol(np.sign(ar(p))==sg); s.poly(p)
    s.pol(1)
def box(*c): r=rect(*c); [s.line(r[i],r[(i+1)%4],.15) for i in range(4)]
def circ(x,y,r): a=np.linspace(0,2*np.pi,49); [s.line((x+r*np.cos(a[i]),y+r*np.sin(a[i])),(x+r*np.cos(a[i+1]),y+r*np.sin(a[i+1])),.15) for i in range(48)]
box(29.8,11,44.2,35.8); text(37,32,'ANTENNA',1.2); text(37,23,'U1 ESP-01S',1.4)
for i,t in enumerate(['G','IO2','IO0','RX']): text(37+(i-1.5)*e,17,t,.8)
for i,t in enumerate(['TX','EN','RS','3V3']): text(37+(i-1.5)*e,10,t,.8)
box(2.7,24.1,5.3,29.3); text(6,28,'5V',1,'l'); text(6,25.46,'GND',1,'l'); text(3,30.2,'J1',1.1,'l')
box(8.2,30.2,15.9,32.8); text(9.5,29.4,'G',.9); text(12.04,29.4,'3V3',.9); text(14.58,29.4,'5V',.9); text(12,34,'J2 AMS1117',1.1)
box(2.7,10.1,5.3,20.3); text(2.7,21.3,'J3 MAX3232',1.1,'l')
for i,t in enumerate(['3V3','TXD','RXD','GND']): text(6,19-i*e,t,1,'l')
circ(21,25,5); text(21,28,'C1',1.2); text(18.5,26.7,'+',1.2); text(21,22,'470uF',1)
box(17.2,15.9,24.8,18.1); text(21,17,'C2',1); text(21,19,'100nF',.9)
for y,n in((12.5,'R2 10k'),(8.5,'R1 10k')): box(17.2,y-1.1,24.8,y+1.1); text(21,y,n,1.1)
box(17,.6,25,6.4); text(21,5.6,'SW1',1); text(21,1.4,'CONFIG',.9)
text(36,6,'SCALE BRIDGE',1.5); text(36,3.6,'REV 2',1.1); s.save()
def drill(fn,items,plated):
    ds=sorted({d for *_,d in items}); o=['M48',';TYPE='+('PLATED' if plated else 'NON_PLATED'),'METRIC,TZ','FMAT,2']+[f'T{i+1}C{d:.3f}' for i,d in enumerate(ds)]+['%','G90','G05']
    for i,d in enumerate(ds): o+=[f'T{i+1}']+[f'X{x:.3f}Y{y:.3f}' for x,y,dd in items if dd==d]
    open(os.path.join(OUT,fn),'w').write('\n'.join(o+['T0','M30'])+'\n')
drill(N+'-PTH.DRL',[(q[3],q[4],q[6]) for q in P],1); drill(N+'-NPTH.DRL',[(x,y,2.2) for x,y in HOLES],0)
import csv
with open(os.path.join(OUT,'..','netlist.csv'),'w',newline='') as fh: w=csv.writer(fh); w.writerow(['ref','pin','net','x_mm','y_mm']); w.writerows([(q[0],q[1],q[2],round(q[3],3),round(q[4],3)) for q in P])
