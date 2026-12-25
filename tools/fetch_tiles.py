#!/usr/bin/env python3
"""Resumable tile downloader.  usage: fetch_tiles.py swiss|eox|dem"""
import sys, os, math, http.client, ssl, threading, queue, time
from urllib.parse import urlparse
if os.path.exists('/etc/ssl/cert.pem'): os.environ.setdefault('SSL_CERT_FILE','/etc/ssl/cert.pem') # python.org builds ship without certificates
ROOT=os.path.join(os.path.dirname(__file__),'..','data','raw')
URL={'swiss':'https://wmts.geo.admin.ch/1.0.0/ch.swisstopo.swissimage/default/current/3857/{z}/{x}/{y}.jpeg',
     'eox':'https://tiles.maps.eox.at/wmts/1.0.0/s2cloudless-2017_3857/default/g/{z}/{y}/{x}.jpg',
     'dem':'https://tiles.mapterhorn.com/{z}/{x}/{y}.webp'}
def merc(la,lo,z):
    n=2**z; return (lo+180)/360*n,(1-math.asinh(math.tan(math.radians(la)))/math.pi)/2*n
W0=40075016.686*math.cos(math.radians(46.2196))
# places that get sharper ground: (lat,lon) polylines + radius (m), per NODE zoom
VALLEY=[(46.10,7.07),(46.17,7.20),(46.2196,7.3267),(46.27,7.45),(46.30,7.62),(46.30,7.88)]
ZERM=[(46.2196,7.3267),(46.10,7.42),(46.02,7.55),(45.9763,7.6586),(46.02,7.75),(46.29,7.88)]
MATT=[(45.9763,7.6586)]; APT=[(46.2160,7.3080),(46.2230,7.3440)]
def segd(px,py,a,b):
    dx,dy=b[0]-a[0],b[1]-a[1]; L=dx*dx+dy*dy
    t=0 if L==0 else max(0,min(1,((px-a[0])*dx+(py-a[1])*dy)/L))
    return math.hypot(px-a[0]-t*dx,py-a[1]-t*dy)
def near(x,y,z,line,r):
    s=W0/2**z; pts=[merc(la,lo,z) for la,lo in line]; 
    if len(pts)==1: pts=pts*2
    return min(segd(x+.5,y+.5,pts[i],pts[i+1]) for i in range(len(pts)-1))*s < r+s*.5
def core(x,y,z):
    k=2**(z-10); return 531*k<=x<535*k and 361*k<=y<365*k
def ring(x,y,z):
    k=2**(z-8); return 131*k<=x<135*k and 89*k<=y<93*k
def nodes():
    """all quadtree nodes that exist: (z,x,y)"""
    out=[]; front=[(8,x,y) for x in range(131,135) for y in range(89,93)]
    while front:
        nx=[]
        for z,x,y in front:
            out.append((z,x,y)); c=[(z+1,2*x+i,2*y+j) for i in(0,1) for j in(0,1)]
            if z+1<=10: ok=True
            elif z+1<=13: ok=all(core(a,b,q) for q,a,b in c)
            elif z+1==14: ok=near(x,y,z,VALLEY,6500) or near(x,y,z,ZERM,4500)
            elif z+1==15: ok=near(x,y,z,APT,5000) or near(x,y,z,MATT,2500)
            elif z+1==16: ok=near(x,y,z,APT,1300)
            else: ok=False
            if ok: nx+=c
        front=nx
    return out
def jobs(kind):
    s=set()
    for z,x,y in nodes():
        if kind=='dem':
            # node uses dem zoom z-1 (512px) + right/bottom border neighbours
            for i in(0,1):
                for j in(0,1): s.add((z-1,(x+i)//2,(y+j)//2))
        elif (kind=='swiss')==(z>=11):
            for i in(0,1):
                for j in(0,1): s.add((z+1,2*x+i,2*y+j))
    return sorted(s)
def main(kind,nt=16):
    q=queue.Queue(); J=jobs(kind); ext={'dem':'webp'}.get(kind,'jpg')
    for z,x,y in J:
        p=f'{ROOT}/{kind}/{z}/{x}_{y}.{ext}'
        if not os.path.exists(p): os.makedirs(os.path.dirname(p),exist_ok=True); q.put((z,x,y,p))
    print(kind,'total',len(J),'todo',q.qsize(),flush=True); bad=[]
    def w():
        c=None
        while True:
            try: z,x,y,p=q.get_nowait()
            except queue.Empty: return
            u=urlparse(URL[kind].format(z=z,x=x,y=y))
            for a in range(4):
                try:
                    c=c or http.client.HTTPSConnection(u.netloc,timeout=20)
                    c.request('GET',u.path,headers={'User-Agent':'tile-fetch/1.0'}); r=c.getresponse(); b=r.read()
                    if r.status==200:
                        open(p+'.t','wb').write(b); os.rename(p+'.t',p); break
                    if r.status in(404,204,400): bad.append((z,x,y,r.status)); break
                    time.sleep(1+a*2)
                except Exception as e: c=None; time.sleep(.5+a)
            else: bad.append((z,x,y,'fail'))
    T=[threading.Thread(target=w) for _ in range(nt)]; [t.start() for t in T]; [t.join() for t in T]
    print(kind,'done; missing',len(bad),bad[:8],flush=True)
if __name__=='__main__': main(sys.argv[1])
