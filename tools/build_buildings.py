"""OSM footprints -> assets/buildings.bin.  record: f32 lon-frac x, y (z0 mercator, double) ... see C++ loader"""
import json,math,struct,random
b=json.load(open('web/osm/buildings.json'))['elements']+[e for e in json.load(open('web/osm/apt.json'))['elements'] if e.get('tags',{}).get('aeroway') in('hangar','terminal')]
LAT0,LON0=46.2196,7.3267
mx=lambda lo:(lo+180)/360; my=lambda la:(1-math.asinh(math.tan(math.radians(la)))/math.pi)/2
W=40075016.686*math.cos(math.radians(LAT0)); X0,Y0=mx(LON0),my(LAT0)
out=[];seen=set();random.seed(1)
for e in b:
    g=e.get('geometry'); t=e.get('tags',{})
    if not g or len(g)<4: continue
    P=[((mx(p['lon'])-X0)*W,(my(p['lat'])-Y0)*W) for p in g[:-1]]
    k=(round(P[0][0]),round(P[0][1]),len(P)); 
    if k in seen: continue
    seen.add(k)
    # drop near-duplicate and collinear points
    Q=[]
    for i,p in enumerate(P):
        a,c=P[i-1],P[(i+1)%len(P)]; cr=abs((p[0]-a[0])*(c[1]-p[1])-(p[1]-a[1])*(c[0]-p[0])); L=math.dist(a,c)+1e-6
        if math.dist(a,p)>.3 and cr/L>.12: Q.append(p)
    P=Q
    if len(P)<3 or len(P)>60: continue
    A=sum(P[i-1][0]*P[i][1]-P[i][0]*P[i-1][1] for i in range(len(P)))/2
    if abs(A)<12: continue
    if A<0: P=P[::-1]
    A=abs(A); ty=t.get('building',''); 
    try: h=float(t.get('height','').split()[0].replace('m',''))
    except Exception:
        try: h=float(t['building:levels'])*3+1
        except Exception:
            h={'apartments':13,'industrial':8,'garage':2.6,'garages':2.6,'shed':2.6,'church':11,'hangar':9,'warehouse':8,'school':10,'greenhouse':3.5}.get(ty) or (3 if A<35 else 5.6+random.random()*1.6 if A<220 else 8+random.random()*4 if A<700 else 9)
    if t.get('aeroway')=='hangar': h=9
    big=A>450 or ty in('industrial','apartments','warehouse','hangar','garage','garages','greenhouse') or t.get('aeroway')
    out.append((sum(p[0] for p in P)/len(P),sum(p[1] for p in P)/len(P),h,0 if big and len(P)!=4 or A>900 else 1,P))
with open('assets/buildings.bin','wb') as f:
    f.write(struct.pack('<I',len(out)))
    for cx,cy,h,r,P in out: f.write(struct.pack('<fffHH',cx,cy,h,r,len(P))); f.write(b''.join(struct.pack('<hh',round((x-cx)*20),round((y-cy)*20)) for x,y in P))
print(len(out),'buildings')
r=[(46.2168643,7.3153979),(46.2219806,7.3393703),(46.2166901,7.3145956)]
for la,lo in r: print('rwy',(mx(lo)-X0)*W,(my(la)-Y0)*W)
for e in json.load(open('web/osm/apt.json'))['elements']:
    t=e.get('tags',{})
    if t.get('aeroway') in('windsock','threshold') or t.get('service')=='aircraft_control' or 'tower' in str(t): print(t,e.get('lat') and ((mx(e['lon'])-X0)*W,(my(e['lat'])-Y0)*W) or [((mx(p['lon'])-X0)*W,(my(p['lat'])-Y0)*W) for p in e['geometry'][:3]])
