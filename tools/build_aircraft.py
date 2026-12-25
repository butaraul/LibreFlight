"""Refine the FlightGear F-16 in Blender and export it for the simulator.
   out: assets/f16.bin (vertices+indices), assets/f16.txt (materials, parts, animations), assets/tex/*"""
import sys,os,bpy,bmesh,math,struct,time,numpy as np
sys.path.insert(0,os.path.dirname(os.path.abspath(__file__)))
from mathutils import Matrix,Vector
import acload as A, preview as P
ROOT=os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)),'..')); M=A.ROOT+'/Models/'; OUT=ROOT+'/assets'; os.makedirs(OUT+'/tex',exist_ok=True)
QUICK='--quick' in sys.argv; T00=time.time(); LIV=M+'Liveries/Block40/88-0413.png'
def log(*a): print('##',round(time.time()-T00,1),*a,flush=True)
P.wipe(); reg={}
# ---------------------------------------------------------------- load
ext=A.load_ac(M+'f16.ac')
import xml.etree.ElementTree as ET
for names,an in A.anims(ET.parse(M+'F-16.xml').getroot(),Matrix()):
    for o in ext:
        if names and o['ac'] in names: reg.setdefault(o.name,[]).append(an)
noz=A.load_xml(M+'nozzle-GE.xml',Matrix.Translation((4.61285-7.74,-1.4827,1.25336)),'noz.',reg=reg)
R=lambda x,y,z,p:Matrix.Translation((x,y,z))@Matrix.Rotation(math.radians(p),4,'Y')
W=M+'Armament/Weapons/'; st=[]
st+=A.load_ac(W+'AIM-120/AIM-120B_LW.ac',R(.93,-4.885,-.025,-3.5),'m1.'); st+=A.load_ac(W+'AIM-120/AIM-120B_RW.ac',R(.93,4.885,-.025,-3.5),'m9.')
for y in(-3.7,3.7): st+=A.load_ac(W+'AIM-9X/AIM-9X.ac',R(1.275,y,-.32,-3.5),'m2.')
drop=('Flame','Chute','Afetr','Logo','Vstab','RNLAF','Inside','Rect','Transparency','ogos')
def kill(o): bpy.data.objects.remove(o,do_unlink=True)
def filt(L,f):
    k=[]
    for o in L:
        if f(o): kill(o)
        else: k.append(o)
    return k
ext=filt(ext,lambda o:any(d in o.name for d in drop)); st=filt(st,lambda o:any(d in o.name.lower() for d in('flame','smoke','exhaust')))
noz=filt(noz,lambda o:o['ac'] in('InNozzleROpen',))
print('NOZ',[(o.name,[round(min(v.co[i] for v in o.data.vertices),2) for i in range(3)],[round(max(v.co[i] for v in o.data.vertices),2) for i in range(3)]) for o in noz][:3]); print('ST',[(o.name,len(o.data.polygons)) for o in st])
pil=A.load_ac(M+'pilot_externalview.ac',Matrix(),'pil.'); 
print('PIL',[(o.name,len(o.data.polygons),[round(sum(v.co[i] for v in o.data.vertices)/len(o.data.vertices),2) for i in range(3)]) for o in pil])
pil=filt(pil,lambda o:any(q in o.name.lower() for q in('mount','paper','spring','torus')))
ck=A.load_xml(M+'Cockpit/Main/cockpit.xml',skip=('HUDa','HUDb','HUDd','knee1','knee2','F-16-FS-B10','EHSI','CDU'),reg=reg)
def ckdrop(o):
    n=o.name; 
    return o['src']=='MLU_threat_warning_prime.ac' or n.endswith('_lit') or 'HUDImage' in n or n.endswith(('-on','_b10','_B10','BackGlassCover','tissue')) or (n.startswith('MISC') and 'b15' in n) or 'block-15' in n or o['ac'] in('rdy','disc','ar_nws','HSI_out-of-range-flag','HSI_off-flag','ADI_off-flag','ADI_aux-flag','ADI_gs-flag','ADI_loc-flag','AOA_off-flag','VSI_off-flag-inverted','HSI_brg-validity-flag')
ck=filt(ck,ckdrop); log('loaded',len(ext),len(noz),len(st),len(ck))
# altimeter face (missing from the source kit): a screen quad drawn by the simulator
def quad(name,c,r,u,w,h):
    c,r,u=Vector(c),Vector(r).normalized(),Vector(u).normalized(); me=bpy.data.meshes.new(name); me.from_pydata([c-r*w-u*h,c+r*w-u*h,c+r*w+u*h,c-r*w+u*h],[],[(0,1,2,3)])
    uv=me.uv_layers.new(name='UV'); uv.data.foreach_set('uv',[0,1,1,1,1,0,0,0]); o=bpy.data.objects.new(name,me); o['ac']=name;o['src']='made'; bpy.context.scene.collection.objects.link(o); return o
asi=[o for o in ck if o.name.startswith('ASI.ASI_face')][0]; hs=[o for o in ck if o.name.startswith('ASI.ASI_mount')]; V=[v.co for v in asi.data.vertices]; c=sum(V,Vector())/len(V); print('ASI',c,asi.data.polygons[0].normal,[max(v[i] for v in V)-min(v[i] for v in V) for i in range(3)])
nrm=Vector(asi.data.polygons[0].normal); 
if nrm.x<0: nrm=-nrm
up=(Vector((0,0,1))-nrm*nrm.z).normalized(); alt=quad('ALTI',(c.x,-c.y,c.z)+Vector() if False else Vector((c.x,-c.y,c.z))+nrm*.003,(0,1,0),up,.040,.040); ck.append(alt)
# ---------------------------------------------------------------- shape refinement
def act(o):
    for q in bpy.context.selected_objects: q.select_set(False)
    o.select_set(True); bpy.context.view_layer.objects.active=o
def weld(o,d=1e-4):
    b=bmesh.new(); b.from_mesh(o.data); bmesh.ops.remove_doubles(b,verts=b.verts,dist=d); b.to_mesh(o.data); b.free()
def subsurf(o,lv,ang=32,bcrease=1.0):
    b=bmesh.new(); b.from_mesh(o.data); cl=b.edges.layers.float.get('crease_edge') or b.edges.layers.float.new('crease_edge')
    for e in b.edges:
        if len(e.link_faces)!=2: e[cl]=bcrease
        else:
            a=e.calc_face_angle(0); e[cl]=1.0 if a>math.radians(ang) else 0.0; e.smooth=a<=math.radians(ang)
        
    for f in b.faces: f.smooth=True
    b.to_mesh(o.data); b.free(); act(o); m=o.modifiers.new('s','SUBSURF'); m.levels=m.render_levels=lv; m.uv_smooth='PRESERVE_BOUNDARIES'; bpy.ops.object.modifier_apply(modifier='s')
for o in ext:
    weld(o); n=o['ac']
    if n in('CanopyForwardOutside','CanopyBackOutside'): subsurf(o,1,60)
    elif 'Tire' in n: subsurf(o,2,40)
    elif n in('RadarDomeTop','AirIntake','USAF_Tailroot','CanopyFrame','NozzleRing','PitotTube','Poly.001'): subsurf(o,1,28)
    elif 'Strut' in n and len(o.data.polygons)<60: subsurf(o,1,50)
for o in noz: weld(o); subsurf(o,1,40)
def densify(o,mx):
    b=bmesh.new(); b.from_mesh(o.data); bmesh.ops.triangulate(b,faces=[f for f in b.faces if len(f.verts)>4])
    for k in range(7):
        E=[e for e in b.edges if e.calc_length()>mx]
        if not E or len(b.faces)>40000: break
        bmesh.ops.subdivide_edges(b,edges=E,cuts=1,use_grid_fill=True)
    b.to_mesh(o.data); b.free()
for o in ck:
    if o['src']=='cockpit.ac' and not o.name.startswith(('hud-optic','screws')): densify(o,.05)
for o in ext:
    if len(o.data.polygons)>4 and o['ac'] not in('CanopyForwardOutside','CanopyBackOutside'): densify(o,.35)
log('refined')
# ---------------------------------------------------------------- textures
os.system(f'cp "{LIV}" "{OUT}/tex/f16.png"')
im=bpy.data.images.load(LIV); w,h=im.size; px=np.empty(w*h*4,np.float32); im.pixels.foreach_get(px); px=px.reshape(h,w,4); lum=px[...,:3]@np.array([.3,.59,.11],np.float32)
def blur(a,r):
    k=np.exp(-np.arange(-3*r,3*r+1)**2/(2*r*r)).astype(np.float32); k/=k.sum()
    for ax in(0,1): a=np.apply_along_axis(lambda v:np.convolve(np.pad(v,3*r,'edge'),k,'valid'),ax,a)
    return a.astype(np.float32)
hp=np.clip((lum-blur(lum,4))*3,-.5,.12); hh=blur(hp,1)*.75+hp*.25
gx=np.roll(hh,-1,1)-np.roll(hh,1,1); gy=np.roll(hh,-1,0)-np.roll(hh,1,0)
N=np.dstack([-gx*2.2,-gy*2.2,np.ones_like(gx)]); N/=np.linalg.norm(N,axis=2,keepdims=True)
grime=blur(np.random.default_rng(3).random((h//8,w//8)).astype(np.float32),3); grime=(grime-grime.min())/np.ptp(grime); grime=np.kron(grime,np.ones((8,8),np.float32)); grime=blur(grime,4)
rough=np.clip(.50+.20*(grime-.5)-hp*.35,.28,.9)
def save(a,name):
    i=bpy.data.images.new(name,a.shape[1],a.shape[0],float_buffer=False); i.colorspace_settings.name='Non-Color'; i.pixels.foreach_set(np.dstack([a,np.ones(a.shape[:2],np.float32)]).astype(np.float32).ravel()); i.filepath_raw=f'{OUT}/tex/{name}.png'; i.file_format='PNG'; i.save()
save(np.dstack([N[...,0]*.5+.5,N[...,1]*.5+.5,rough]),'f16_nr'); log('maps')
# ---------------------------------------------------------------- merge by (group, animation) and bake shading
def key(o,g): return (g,repr(reg.get(o.name,[])))
SCREENS={'MFDimage1':1,'MFDimage2':2,'PFDscreen':4,'ALTI':5}
def glass(o): return 'Canopy' in o.name and 'side' in o.name or o.name.startswith('HUDc.BackGlass')
groups={}
for g,L in((0,ext+noz),(1,st),(2,pil),(3,ck)):
    for o in L:
        if not o.data.polygons: continue
        s=SCREENS.get(o['ac'],0); tx=[m.get('tex','') for m in o.data.materials if m]
        if o.name=='DED.poly.003': s=3
        if o.name in('DED.poly.002','PFD.poly.004'):
            for i,m in enumerate(o.data.materials): o.data.materials[i]=m.copy()
            for m in o.data.materials: m['tex']=''; m['rgb']=(.12,.12,.13)
        if o['src']=='US_threat_warning_prime.ac': print('RWR',o.name,tx)
        kind='G' if glass(o) else f'S{s}' if s else 'O'
        if s: print('SCREEN',s,o.name,tx,len(o.data.polygons))
        k=key(o,g)+(kind, o['ac'] if kind!='O' or o['ac'] in('up','down','steady') or o['ac'].startswith('GEAR-') else '')
        groups.setdefault(k,[]).append(o)
parts=[]
for k,L in groups.items():
    an=reg.get(L[0].name,[]); nm=L[0].name
    act(L[0])
    for o in L[1:]: o.select_set(True)
    if len(L)>1: bpy.ops.object.join()
    o=L[0]; 
    if not o.data.materials: o.data.materials.append(bpy.data.materials.new('screenmat'))
    parts.append((o,k[0],k[2],an,nm))
log('parts',len(parts))
sc=bpy.context.scene; sc.render.engine='CYCLES'; sc.cycles.samples=4 if QUICK else 14; sc.cycles.use_denoising=False
try:
    pr=bpy.context.preferences.addons['cycles'].preferences; pr.compute_device_type='METAL'; pr.get_devices(); [setattr(d,'use',True) for d in pr.devices]; sc.cycles.device='GPU'
except Exception as e: print('gpu',e)
for i in sc.world.node_tree.nodes: pass
sc.world.light_settings.distance=1.2
for o,g,kd,an,nm in parts:
    if kd=='G' or g==2: o.hide_render=True      # glass and pilot must not shade the rest
for o,g,kd,an,nm in parts:
    c=o.data.color_attributes.new('AO','FLOAT_COLOR','POINT'); o.data.color_attributes.active_color=c
    if kd=='G' or g==2: c.data.foreach_set('color',[1.0]*(4*len(c.data)))
def bake(L):
    for q in bpy.context.selected_objects: q.select_set(False)
    for o in L: o.select_set(True)
    bpy.context.view_layer.objects.active=L[0]; bpy.ops.object.bake(type='AO',target='VERTEX_COLORS')
bk=[p[0] for p in parts if not(p[2]=='G' or p[1]==2)]; bake(bk); log('AO baked')
# ---------------------------------------------------------------- export
mats=[];midx={};texs={}
def texname(p):
    if not p or not os.path.exists(p): return '-'
    b=os.path.basename(p)
    if b=='f16.png' and os.path.dirname(p).endswith('Models'): return 'f16.png'
    if p in texs: return texs[p]
    n=b.replace(' ','_'); 
    if n in texs.values(): n=os.path.basename(os.path.dirname(p)).replace(' ','_')+'_'+n
    texs[p]=n; os.system(f'cp "{p}" "{OUT}/tex/{n}"'); return n
def matid(m,g,kd,nm):
    if kd.startswith('S'): t=('-',(0,0,0),.25,0,0,'screen'+kd[1:])
    else:
        n=m.name.lower() if m else ''; tx=texname(m.get('tex','')) if m else '-'; c=[x**2.2 for x in m.get('rgb',(.8,.8,.8))] if m else (.5,)*3; r,mt,em,fl=.55,0,0,'opaque'
        if tx!='-': c=(1,1,1)
        if kd=='G': tx,c,r,fl='-',(.93,.88,.70) if g==0 else (.8,1,.9),.03,'glass'
        elif g==0:
            if 'strut' in n: r,c=.35,(.85,.86,.86)
            elif 'oleo' in n: r,mt,c=.12,1,(.75,.75,.76)
            elif 'engine' in n or 'nozzle' in tx: r,mt=.42,.6
            elif 'red' in n: c,em=(1,.02,.01),6
            elif 'green' in n: c,em=(.0,.9,.25),6
            elif 'emissive' in n: em=.6
        elif g==3: r=.62; em=float(m.get('emis',0))*.25 if m else 0
        t=(tx,tuple(round(float(x),4) for x in c),r,mt,round(em,3),fl)
    if t not in midx: midx[t]=len(mats); mats.append(t)
    return midx[t]
vb=[];ib=[];nv=0;ni=0;lines=[]
for o,g,kd,an,nm in parts:
    me=o.data; me.calc_loop_triangles(); nl=len(me.loops)
    if nl==0: continue
    co=np.empty(len(me.vertices)*3,np.float32); me.vertices.foreach_get('co',co); co=co.reshape(-1,3)
    vi=np.empty(nl,np.int32); me.loops.foreach_get('vertex_index',vi); nr=np.empty(nl*3,np.float32); me.corner_normals.foreach_get('vector',nr); nr=nr.reshape(-1,3)
    uv=np.zeros(nl*2,np.float32); 
    if me.uv_layers: (me.uv_layers.get('UV') or me.uv_layers[0]).data.foreach_get('uv',uv)
    uv=uv.reshape(-1,2).copy(); uv[:,1]=1-uv[:,1]
    ao=np.empty(len(me.vertices)*4,np.float32); me.color_attributes['AO'].data.foreach_get('color',ao); ao=ao.reshape(-1,4)[:,0]
    P3=co[vi]
    if kd.startswith('S'):
        n=nr.mean(0); n/=np.linalg.norm(n); n=n if n[0]>0 else -n; u=np.array([0,1,0.]); v=np.array([0,0,1.])-n*n[2]; v/=np.linalg.norm(v)
        a=P3@u; b=P3@v; uv=np.stack([(a-a.min())/max(np.ptp(a),1e-6),1-(b-b.min())/max(np.ptp(b),1e-6)],1).astype(np.float32); print('SCR',kd,nm,'size',np.ptp(a),np.ptp(b))
    D=np.concatenate([P3[:,[1,2,0]],nr[:,[1,2,0]],uv,ao[vi][:,None]],1).astype(np.float32)
    nt=len(me.loop_triangles); tl=np.empty(nt*3,np.int32); me.loop_triangles.foreach_get('loops',tl); tm=np.empty(nt,np.int32); me.loop_triangles.foreach_get('material_index',tm); tl=tl.reshape(-1,3)
    U,inv=np.unique(D,axis=0,return_inverse=True); inv=inv.reshape(-1); tl=inv[tl]
    gm={}
    for k in np.unique(tm): gm.setdefault(matid(me.materials[k] if k<len(me.materials) else None,g,kd,nm),[]).append(tl[tm==k])
    for mid,T in gm.items():
        T=np.concatenate(T); lines.append(f'part {nm.replace(" ","_")} {g} {mid} {ni} {T.size} {len(an)}'); ib.append((T+nv).astype(np.uint32).ravel()); ni+=T.size
        for a in an:
            cc,aa=a['c'],a['a']; q=lambda v:(v[1],v[2],v[0]) if a['t']!='tex' else tuple(v)
            lines.append(' '.join(map(str,['anim',a['t'],a['p'],a['f'],a['o'],a['lo'],a['hi'],*[round(x,6) for x in q(cc)],*[round(x,6) for x in q(aa)],a['step'],a['scroll'],len(a['tab']),*[x for e in a['tab'] for x in e]])))
    vb.append(U); nv+=len(U)
with open(OUT+'/f16.bin','wb') as f:
    f.write(struct.pack('<II',nv,ni)); [f.write(v.tobytes()) for v in vb]; [f.write(i.tobytes()) for i in ib]
with open(OUT+'/f16.txt','w') as f:
    for t in mats: f.write(f'mat {t[0]} {t[1][0]} {t[1][1]} {t[1][2]} {t[2]} {t[3]} {t[4]} {t[5]}\n')
    f.write('\n'.join(lines)+'\n')
log('exported verts',nv,'tris',ni//3,'mats',len(mats),'parts',sum(l.startswith('part') for l in lines))
# Blender source for later edits + beauty renders
im2=bpy.data.images.load(OUT+'/tex/f16.png')
for m in bpy.data.materials:
    if m.node_tree:
        for n in m.node_tree.nodes:
            if n.type=='TEX_IMAGE' and n.image and n.image.name.startswith('f16.png'): n.image=im2
for o,g,kd,an,nm in parts: o.hide_render=False
P.shot('/tmp/ref1.png',(-10,-8,2.2),(-.8,0,-.2),42,res=(1400,850)); P.shot('/tmp/ref2.png',(9.5,6.5,3),(0,0,0),42,res=(1400,850))
bpy.ops.wm.save_as_mainfile(filepath=ROOT+'/blender/f16_refined.blend',compress=True); log('done')
