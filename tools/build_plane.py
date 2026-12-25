"""Assemble, refine and export one FlightGear aircraft.  blender -b --python build_plane.py -- <id> [--quick]
   out: assets/<id>.bin/.txt + assets/tex/<id>_*.png . Axes in the file: x right, y up, z aft, origin at the centre of gravity."""
import sys,os,bpy,bmesh,math,struct,time,re,numpy as np
sys.path.insert(0,os.path.dirname(os.path.abspath(__file__)))
from mathutils import Matrix,Vector
import xml.etree.ElementTree as ET, acload as A, preview as P
from plane_defs import DEF,CANON
ID=[a for a in sys.argv[sys.argv.index('--')+1:] if a in DEF][0]; D=DEF[ID]; QUICK='--quick' in sys.argv
ROOT=os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)),'..')); W=ROOT+'/web/planes/'+D['dir']; OUT=ROOT+'/assets'; T00=time.time(); SCR=os.environ.get('SCR','/tmp')
def log(*a): print('##',ID,round(time.time()-T00,1),*a,flush=True)
P.wipe(); reg={}; A.ALIAS=[(r'^/?Aircraft/'+D['alias']+'/',W),(r'^Models/',W+'/Models')]; A.SKIP=r'(?i)effects|/fx|(?<!f)light|marker|smoke|pushback|goldhofert|bowser|trailer|contrail|vapour|flame|afterburner|fuel-dump'+D.get('skip','')
A.NOROOT=D.get('noroot',False); T=Matrix.Translation((-D['cg'][0],0,-D['cg'][1])); L=[]
for f in D['xml']: L+=A.load_xml(W+'/Models/'+f,T,skip=D.get('skipn',()),reg=reg)
drop=re.compile(D['drop'])
def cockpit(o): return '/cockpit' in o['path'].lower() or '/instruments' in o['path'].lower() or '/flightdeck' in o['path'].lower() or bool(re.search(D.get('ckfile',r'^$'),o['src']))
K=[]
for o in L:
    if drop.search(o['ac']) or not o.data.polygons: bpy.data.objects.remove(o,do_unlink=True)
    else: K.append(o)
ext=[o for o in K if not cockpit(o)]; ck=[o for o in K if cockpit(o)]; pil=[o for o in ext if 'pilot' in o['path'].lower()]; ext=[o for o in ext if o not in pil]
log('loaded ext',len(ext),'cockpit',len(ck),'pilot',len(pil))
# --- wheels (contact points for the physics)
def bb(q):
    V=np.array([v.co for o in q for v in o.data.vertices]); return V.min(0),V.max(0)
geom=[]
for nm in('nose','left','right'):
    q=[o for o in ext if re.search(D['wheels'][nm],o['ac'])]; assert q,(nm,'no wheel objects'); a,b=bb(q); r=max((bb([o])[1][2]-bb([o])[0][2])/2 for o in q)
    geom.append(((a[0]+b[0])/2,(a[1]+b[1])/2,a[2],r))
a,b=bb(ext); log('box',a.round(2),b.round(2),'wheels',[tuple(round(float(x),2) for x in g) for g in geom])
# --- canonical animation properties
miss={}
def canon(an):
    out=[]
    for d in an:
        p=d['p'].lstrip('/'); f=1.0; d=dict(d)
        for rx,to,s in D['props']+CANON:
            m=re.fullmatch(rx,p)
            if m: p=m.expand(to); f=s; break
        else: miss.setdefault(p,(d['t'],d['f'],d['o'],d['tab'][:3]))
        if p=='-': continue
        if p.startswith('spin/'): d['f']=math.copysign(1,d['f'] or 1); d['tab']=[]; d['lo'],d['hi'],d['o']=-1e9,1e9,0
        else:
            d['f']*=f
            if d['tab'] and f!=1: d['tab']=sorted((x/f,y) for x,y in d['tab'])
        d['p']=p; out.append(d)
    return out
for o in ext+pil: reg[o.name]=canon(reg.get(o.name,[]))
n0=dict(miss); miss.clear()
for o in ck: reg[o.name]=canon(reg.get(o.name,[]))
log('UNMAPPED ext',n0)
# --- refine: weld, smooth shading by angle, finer mesh for the light bake
def act(o):
    for q in bpy.context.selected_objects: q.select_set(False)
    o.select_set(True); bpy.context.view_layer.objects.active=o
size=float((b-a).max())
for o in ext+ck+pil:
    e=o in ext; B=bmesh.new(); B.from_mesh(o.data); bmesh.ops.remove_doubles(B,verts=B.verts,dist=1e-4 if e else 2e-5); n=o['ac']
    if e and len(B.faces)>5:
        mx=max(size/55,.3); bmesh.ops.triangulate(B,faces=[f for f in B.faces if len(f.verts)>4])
        for k in range(6):
            E=[x for x in B.edges if x.calc_length()>mx]
            if not E or len(B.faces)>30000: break
            bmesh.ops.subdivide_edges(B,edges=E,cuts=1,use_grid_fill=True)
    if e or len(B.faces)>40:
        for f in B.faces: f.smooth=True
        for x in B.edges: x.smooth=len(x.link_faces)==2 and x.calc_face_angle(0)<math.radians(38)
    B.to_mesh(o.data); B.free()
log('refined')
# --- textures: everything to png, skins get panel relief + roughness
texs={}; skins=set()
def texname(p,g):
    if p and 'livery' in D and os.path.exists(p.replace(*D['livery'])): p=p.replace(*D['livery'])
    if not p or not os.path.exists(p): return '-'
    if p in texs: return texs[p]
    n=ID+'_'+re.sub(r'[^A-Za-z0-9]+','_',os.path.splitext(os.path.basename(p))[0])
    while n+'.png' in texs.values(): n+='b'
    im=bpy.data.images.load(p); w,h=im.size
    if not w: return '-'
    mx=4096 if g==0 else 1024
    if max(w,h)>mx: s=mx/max(w,h); im.scale(max(1,int(w*s)),max(1,int(h*s))); w,h=im.size
    px=np.empty(w*h*4,np.float32); im.pixels.foreach_get(px); px=px.reshape(h,w,4)
    if g==0 and not re.search(D.get('cutout',r'^$'),n): px[...,3]=1
    q=bpy.data.images.new(n,w,h,alpha=True); q.pixels.foreach_set(px.ravel()); q.filepath_raw=f'{OUT}/tex/{n}.png'; q.file_format='PNG'; q.save()
    if g==0 and max(w,h)>=1024: relief(px,n); skins.add(n+'.png')
    texs[p]=n+'.png'; return n+'.png'
def blur(a,r):
    k=np.exp(-np.arange(-3*r,3*r+1)**2/(2*r*r)).astype(np.float32); k/=k.sum()
    for ax in(0,1):
        a=np.moveaxis(a,ax,0); p=np.pad(a,((3*r,3*r),(0,0)),'edge'); s=np.zeros_like(a)
        for i,c in enumerate(k): s+=c*p[i:i+a.shape[0]]
        a=np.moveaxis(s,0,ax)
    return a
def relief(px,n):
    h,w=px.shape[:2]; lum=px[...,:3]@np.array([.3,.59,.11],np.float32); hp=np.clip((lum-blur(lum,4))*3,-.5,.12); hh=blur(hp,1)*.75+hp*.25
    gx=np.roll(hh,-1,1)-np.roll(hh,1,1); gy=np.roll(hh,-1,0)-np.roll(hh,1,0); k=D.get('relief',1.6); N=np.dstack([-gx*k,-gy*k,np.ones_like(gx)]); N/=np.linalg.norm(N,axis=2,keepdims=True)
    g=np.random.default_rng(3).random((h//16+2,w//16+2)).astype(np.float32); g=blur(g,3); g=(g-g.min())/np.ptp(g); g=blur(np.kron(g,np.ones((16,16),np.float32))[:h,:w],6)
    R=np.clip(D.get('rough',.48)+.18*(g-.5)-hp*.35,.12,.9); q=bpy.data.images.new(n+'_nr',w,h); q.colorspace_settings.name='Non-Color'
    q.pixels.foreach_set(np.dstack([N[...,0]*.5+.5,N[...,1]*.5+.5,R,np.ones_like(R)]).astype(np.float32).ravel()); q.filepath_raw=f'{OUT}/tex/{n}_nr.png'; q.file_format='PNG'; q.save()
# --- merge parts that move together, bake ambient occlusion
glassre=re.compile(D['glass']); SC=D.get('screens',{})
def isglass(o): return bool(glassre.search(o['ac']))
groups={}
for g,Q in((0,ext),(2,pil),(3,ck)):
    for o in Q:
        s=next((v for k,v in SC.items() if re.fullmatch(k,o.name)),0) if g==3 else 0; kd=f'S{s}' if s else 'G' if isglass(o) else 'O'
        sec=next((k for k,rx in D['break'].items() if re.search(rx,o['ac'])),'') if g==0 else ''   # pieces that come off in a crash
        groups.setdefault((g,repr(reg.get(o.name,[])),kd,o.name if s else sec),[]).append(o)
parts=[]
for k,Q in groups.items():
    an=reg.get(Q[0].name,[]); nm=(k[3] or Q[0]['ac'] or 'p') if k[2]!='O' or k[3] else Q[0]['ac'] or 'p'
    act(Q[0]); [o.select_set(True) for o in Q[1:]]
    if len(Q)>1: bpy.ops.object.join()
    o=Q[0]
    if not o.data.materials: o.data.materials.append(bpy.data.materials.new('plain'))
    parts.append((o,k[0],k[2],an,re.sub(r'\s+','_',nm),k[3]))
sc=bpy.context.scene; sc.render.engine='CYCLES'; sc.cycles.samples=4 if QUICK else 16; sc.cycles.use_denoising=False
try:
    pr=bpy.context.preferences.addons['cycles'].preferences; pr.compute_device_type='METAL'; pr.get_devices(); [setattr(d,'use',True) for d in pr.devices]; sc.cycles.device='GPU'
except Exception as e: print('gpu',e)
sc.world.light_settings.distance=min(size*.06,3); bk=[]
for o,g,kd,an,nm,s in parts:
    o.data.validate(); c=o.data.color_attributes.new('AO','FLOAT_COLOR','POINT'); o.data.color_attributes.active_color=c; o.hide_render=kd=='G' or g==2
    if o.hide_render: c.data.foreach_set('color',[1.0]*(4*len(c.data)))
    else: bk.append(o)
# one joined copy without materials: a single scene build instead of one per part
VV=[];FF=[];LS=[];base=0
for o in bk:
    me=o.data; v=np.empty(len(me.vertices)*3,np.float32); me.vertices.foreach_get('co',v); l=np.empty(len(me.loops),np.int32); me.loops.foreach_get('vertex_index',l); t=np.empty(len(me.polygons),np.int32); me.polygons.foreach_get('loop_total',t); VV.append(v); FF.append(l+base); LS.append(t); base+=len(me.vertices)
v=np.concatenate(VV); l=np.concatenate(FF); t=np.concatenate(LS); me=bpy.data.meshes.new('bake'); me.vertices.add(base); me.vertices.foreach_set('co',v); me.loops.add(len(l)); me.loops.foreach_set('vertex_index',l); me.polygons.add(len(t)); me.polygons.foreach_set('loop_start',np.concatenate([[0],np.cumsum(t)[:-1]]).astype(np.int32)); me.update(calc_edges=True)
J=bpy.data.objects.new('bake',me); sc.collection.objects.link(J); me.materials.append(bpy.data.materials.new('bakeplain')); c=me.color_attributes.new('AO','FLOAT_COLOR','POINT'); me.color_attributes.active_color=c
for o,*_ in parts: o.hide_render=True
act(J); bpy.ops.object.bake(type='AO',target='VERTEX_COLORS'); r=np.empty(base*4,np.float32); me.color_attributes['AO'].data.foreach_get('color',r); i=0
for o in bk: n=len(o.data.vertices); o.data.color_attributes['AO'].data.foreach_set('color',r[i*4:(i+n)*4]); i+=n
print('AO range',r[::4].min(),r[::4].mean(),r[::4].max()); bpy.data.objects.remove(J,do_unlink=True)
log('AO baked',len(parts),'parts')
# --- export
mats=[];midx={}; metal=re.compile(D.get('metal',r'^$'))
def matid(m,g,kd,nm):
    if kd[0]=='S': t=('-',(0,0,0),.25,0,0,'screen'+kd[1:])
    else:
        n=m.name.lower() if m else ''; tx=texname(m.get('tex',''),g) if m and kd!='G' else '-'; c=tuple(round(float(x)**2.2,4) for x in m.get('rgb',(.7,.7,.7))) if m else (.4,)*3; r,mt,em,fl=D.get('rough',.48) if g==0 else .62,0,0,'opaque'
        if tx!='-': c=(1,1,1)
        if kd=='G': c,r,fl=(.9,.95,.95),.03,'glass'
        elif metal.search(nm): r,mt=.38,.75
        if tx in skins and mt==0: fl='skin'
        if g==3 and m: em=round(float(m.get('emis',0))*.25,3)
        t=(tx,c,r,mt,em,fl)
    if t not in midx: midx[t]=len(mats); mats.append(t)
    return midx[t]
vb=[];ib=[];nv=ni=0;lines=[]
for o,g,kd,an,nm,sec in parts:
    me=o.data; me.calc_loop_triangles(); nl=len(me.loops)
    if not nl: continue
    co=np.empty(len(me.vertices)*3,np.float32); me.vertices.foreach_get('co',co); co=co.reshape(-1,3); vi=np.empty(nl,np.int32); me.loops.foreach_get('vertex_index',vi); nr=np.empty(nl*3,np.float32); me.corner_normals.foreach_get('vector',nr); nr=nr.reshape(-1,3)
    uv=np.zeros(nl*2,np.float32)
    if me.uv_layers: (me.uv_layers.get('UV') or me.uv_layers[0]).data.foreach_get('uv',uv)
    uv=uv.reshape(-1,2).copy(); uv[:,1]=1-uv[:,1]; ao=np.empty(len(me.vertices)*4,np.float32); me.color_attributes['AO'].data.foreach_get('color',ao); ao=ao.reshape(-1,4)[:,0]; P3=co[vi]
    if kd[0]=='S':
        n=nr.mean(0); n/=np.linalg.norm(n); n=n if n[0]>0 else -n; u=np.array([0,1,0.]); v=np.array([0,0,1.])-n*n[2]; v/=np.linalg.norm(v); q=P3@u; r=P3@v
        if np.ptp(q)>3*np.ptp(r): q=np.where(q>0,q-q[q>0].min(),q-q.min())   # captain and first officer in one object
        uv=np.stack([(q-q.min())/max(np.ptp(q),1e-6),1-(r-r.min())/max(np.ptp(r),1e-6)],1).astype(np.float32); print('SCR',kd,nm,np.ptp(q),np.ptp(r))
    X=np.nan_to_num(np.concatenate([P3[:,[1,2,0]],nr[:,[1,2,0]],uv,ao[vi][:,None]],1).astype(np.float32)); nt=len(me.loop_triangles); tl=np.empty(nt*3,np.int32); me.loop_triangles.foreach_get('loops',tl); tm=np.empty(nt,np.int32); me.loop_triangles.foreach_get('material_index',tm); tl=tl.reshape(-1,3)
    U,inv=np.unique(X,axis=0,return_inverse=True); tl=inv.reshape(-1)[tl]; gm={}
    for k in np.unique(tm): gm.setdefault(matid(me.materials[k] if k<len(me.materials) else None,g,kd,nm),[]).append(tl[tm==k])
    for mid,Q in gm.items():
        Q=np.concatenate(Q); lines.append(f'part {nm} {g} {mid} {ni} {Q.size} {len(an)}'); ib.append((Q+nv).astype(np.uint32).ravel()); ni+=Q.size
        if sec: lines.append(f'section {sec}')
        for d in an:
            q=lambda v:(v[1],v[2],v[0]) if d['t']!='tex' else tuple(v)
            lines.append(' '.join(map(str,['anim',d['t'],d['p'],d['f'],d['o'],d['lo'],d['hi'],*[round(x,6) for x in q(d['c'])],*[round(x,6) for x in q(d['a'])],d['step'],d['scroll'],len(d['tab']),*[x for e in d['tab'] for x in e]])))
    vb.append(U); nv+=len(U)
with open(f'{OUT}/{ID}.bin','wb') as f: f.write(struct.pack('<II',nv,ni)); [f.write(v.tobytes()) for v in vb]; [f.write(i.tobytes()) for i in ib]
with open(f'{OUT}/{ID}.txt','w') as f:
    for g in geom: f.write('wheel '+' '.join('%.4f'%x for x in(-g[0],g[1],-g[2],g[3]))+'\n')
    f.write('box '+' '.join('%.3f'%float(x) for x in(*a,*b))+'\n')
    for t in mats: f.write(f'mat {t[0]} {t[1][0]} {t[1][1]} {t[1][2]} {t[2]} {t[3]} {t[4]} {t[5]}\n')
    f.write('\n'.join(lines)+'\n')
log('exported verts',nv,'tris',ni//3,'mats',len(mats),'parts',sum(l.startswith('part') for l in lines),'skins',sorted(skins))
for o,g,kd,an,nm,s in parts: o.hide_render=False
for m in bpy.data.materials:                      # opaque skins in the saved Blender file as well
    if m.node_tree:
        for l in list(m.node_tree.links):
            if l.to_socket.name=='Alpha' and not glassre.search(m.name): m.node_tree.links.remove(l)
P.shot(f'{SCR}/pl_{ID}.png',(-size*.85,-size*.7,size*.28),(0,0,0),42,res=(900,560)); os.makedirs(ROOT+'/blender',exist_ok=True)
bpy.context.preferences.filepaths.save_version=0; bpy.ops.wm.save_as_mainfile(filepath=f'{ROOT}/blender/{ID}.blend',compress=True); log('done')
