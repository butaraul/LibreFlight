"""Airport kit modelled in Blender -> assets/airport.bin/.txt (same format as the aircraft; materials are plain colours)."""
import bpy,bmesh,math,struct,os,sys,numpy as np
from mathutils import Matrix,Vector
sys.path.insert(0,os.path.dirname(os.path.abspath(__file__))); import preview as P
ROOT=os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)),'..')); P.wipe()
MAT={'concrete':((.52,.51,.48),.85,0,0),'white':((.80,.80,.78),.6,0,0),'dark':((.05,.055,.06),.4,0,0),'glass':((.05,.08,.085),.06,0,0),'steel':((.45,.46,.47),.38,.8,0),'red':((.62,.05,.03),.55,0,0),'orange':((.9,.22,.02),.7,0,0),'yellow':((.85,.55,.03),.6,0,0),'lampw':((1,.93,.75),.3,0,40),'lampr':((1,.05,.02),.3,0,40),'lampg':((.1,1,.4),.3,0,40)}
mt={}
for k,(c,r,m,e) in MAT.items():
    q=bpy.data.materials.new(k); q.use_nodes=True; b=q.node_tree.nodes['Principled BSDF']; b.inputs['Base Color'].default_value=(*c,1); b.inputs['Roughness'].default_value=r; b.inputs['Metallic'].default_value=m; mt[k]=q
cur=[]
def add(mat,bev=0):
    o=bpy.context.object; o.data.materials.clear(); o.data.materials.append(mt[mat])
    if bev: m=o.modifiers.new('b','BEVEL'); m.width=bev; m.segments=2; m.limit_method='ANGLE'
    cur.append(o); return o
def box(x,y,z,sx,sy,sz,mat,bev=.03,rz=0): bpy.ops.mesh.primitive_cube_add(size=1,location=(x,y,z),rotation=(0,0,rz)); o=bpy.context.object; o.scale=(sx,sy,sz); bpy.ops.object.transform_apply(location=False,rotation=False,scale=True); return add(mat,bev)
def cyl(x,y,z,r1,r2,h,mat,n=24,rot=(0,0,0),bev=0): bpy.ops.mesh.primitive_cone_add(vertices=n,radius1=r1,radius2=r2,depth=h,location=(x,y,z),rotation=rot); o=add(mat,bev); bpy.ops.object.shade_auto_smooth(angle=.6) if n>8 else 0; return o
def done(name):
    global cur
    for q in bpy.context.selected_objects: q.select_set(False)
    for o in cur: o.select_set(True)
    bpy.context.view_layer.objects.active=cur[0]; bpy.ops.object.convert(target='MESH'); bpy.ops.object.join(); o=bpy.context.object; bpy.ops.object.transform_apply(location=True,rotation=True,scale=True); o.name=name; cur=[]; return o
# --- control tower (metres, z up)
box(0,0,2.2,16,11,4.4,'white',.08); box(0,0,4.55,16.5,11.5,.3,'dark'); 
for i in range(7): box(-6.6+i*2.2,-5.52,2.4,1.6,.1,1.5,'glass',0); box(-6.6+i*2.2,5.52,2.4,1.6,.1,1.5,'glass',0)
box(0,0,11,5.2,5.2,14,'concrete',.12); [box(sx*2.63,0,10+i*3,.1,1.2,1.5,'glass',0) for sx in(-1,1) for i in range(3)]
cyl(0,0,18.3,3.1,4.9,1.4,'concrete',8,(0,0,math.pi/8)); cyl(0,0,19.15,5.3,5.3,.3,'white',8,(0,0,math.pi/8),.05)
cyl(0,0,20.9,4.0,4.7,3.0,'glass',8,(0,0,math.pi/8)); cyl(0,0,22.6,5.2,5.0,.45,'white',8,(0,0,math.pi/8),.08); cyl(0,0,22.95,3.0,2.8,.35,'dark',8,(0,0,math.pi/8))
for i in range(8):
    a=math.pi/8+i*math.pi/4; a2=a+math.pi/4; e=cyl(4.36*math.cos(a),4.36*math.sin(a),20.9,.09,.09,3.05,'white',6); e.rotation_euler=(-.23*math.sin(a),.23*math.cos(a),0)
    for zz in(19.7,20.15):
        p,q=Vector((5.2*math.cos(a),5.2*math.sin(a),zz)),Vector((5.2*math.cos(a2),5.2*math.sin(a2),zz)); d=q-p; o=cyl(*((p+q)/2),.03,.03,d.length,'steel',6); o.rotation_euler=d.to_track_quat('Z','Y').to_euler()
    cyl(5.2*math.cos(a),5.2*math.sin(a),19.75,.03,.03,.95,'steel',6)
for x,y,h in((1.2,.6,4),(-1.3,.8,5.5),(.2,-1.4,3)): cyl(x,y,23+h/2,.05,.03,h,'steel',8)
cyl(0,0,23.5,.35,.35,.5,'lampr',12); tower=done('tower')
# --- windsock
cyl(0,0,3.2,.09,.06,6.4,'white',12); 
for i in range(5): cyl(.35+i*.62,0,6.2-.05*i*i*.35,.34-.045*i,.295-.045*i,.62,'orange' if i%2==0 else 'white',16,(0,math.pi/2+.03+.05*i,0))
cyl(0,0,.1,.6,.6,.2,'concrete',16); done('windsock')
# --- runway edge light, threshold lights, approach mast, PAPI
def lamp(n,m): cyl(0,0,.14,.06,.05,.28,'yellow',10); cyl(0,0,.33,.085,.06,.11,m,12); done(n)
lamp('edge','lampw'); lamp('edgered','lampr'); lamp('edgegreen','lampg')
cyl(0,0,.9,.05,.05,1.8,'orange',8); box(0,0,1.85,2.6,.08,.08,'orange',0); [cyl(-1.2+i*.6,-.05,1.95,.10,.10,.12,'lampw',12,(math.pi/2,0,0)) for i in range(5)]; done('approach')
box(0,0,.45,.9,.7,.32,'yellow',.03); [cyl(sx*.3,sy*.22,.15,.03,.03,.3,'steel',8) for sx in(-1,1) for sy in(-1,1)]; box(0,-.36,.47,.7,.03,.16,'glass',0); done('papi')
# --- fuel bowser + tug for the apron
box(0,0,1.5,2.4,6.2,1.5,'white',.25); box(0,4.3,1.35,2.35,1.9,2.0,'white',.15); box(0,5.0,1.85,2.2,.65,.75,'glass',.05); box(0,.6,.7,2.2,9,.3,'dark',.05); [cyl(sx*1.05,y,.5,.5,.5,.35,'dark',24,(0,math.pi/2,0),.04) for sx in(-1,1) for y in(-2.2,-1.1,4.1)]; box(0,-3.15,1.5,2.0,.1,1.0,'red',0); cyl(0,4.3,2.45,.12,.1,.18,'orange',12); done('bowser')
box(0,0,.75,1.7,3.2,.7,'yellow',.08); box(0,-.5,1.35,1.3,1.0,.6,'dark',.06); [cyl(sx*.75,y,.4,.4,.4,.3,'dark',20,(0,math.pi/2,0),.04) for sx in(-1,1) for y in(-1.05,1.05)]; done('tug')
obs=[o for o in bpy.context.scene.objects if o.type=='MESH']
for i,o in enumerate(obs): o.location=(i*60,0,0)
bpy.context.view_layer.update(); s=bpy.context.scene; s.render.engine='CYCLES'; s.cycles.samples=24; s.world.light_settings.distance=4
for o in obs:
    b=bmesh.new(); b.from_mesh(o.data); bmesh.ops.triangulate(b,faces=b.faces); 
    if o.name=='tower':
        for k in range(4):
            E=[e for e in b.edges if e.calc_length()>1.5]
            if E: bmesh.ops.subdivide_edges(b,edges=E,cuts=1); bmesh.ops.triangulate(b,faces=b.faces)
    b.to_mesh(o.data); b.free(); c=o.data.color_attributes.new('AO','FLOAT_COLOR','POINT'); o.data.color_attributes.active_color=c; o.select_set(True)
bpy.context.view_layer.objects.active=obs[0]; bpy.ops.object.bake(type='AO',target='VERTEX_COLORS')
names=list(MAT); vb=[];ib=[];nv=ni=0;L=[f'mat - {c[0]} {c[1]} {c[2]} {r} {m} {e} opaque' for c,r,m,e in MAT.values()]
for o in obs:
    me=o.data; me.calc_loop_triangles(); n=len(me.loops); vi=np.empty(n,np.int32); me.loops.foreach_get('vertex_index',vi); co=np.empty(len(me.vertices)*3,np.float32); me.vertices.foreach_get('co',co); nr=np.empty(n*3,np.float32); me.corner_normals.foreach_get('vector',nr); ao=np.empty(len(me.vertices)*4,np.float32); me.color_attributes['AO'].data.foreach_get('color',ao)
    co=co.reshape(-1,3)[vi]; nr=nr.reshape(-1,3); D=np.concatenate([co[:,[0,2,1]]*[1,1,-1],nr[:,[0,2,1]]*[1,1,-1],np.zeros((n,2)),ao.reshape(-1,4)[vi,:1]],1).astype(np.float32)
    nt=len(me.loop_triangles); tl=np.empty(nt*3,np.int32); me.loop_triangles.foreach_get('loops',tl); tm=np.empty(nt,np.int32); me.loop_triangles.foreach_get('material_index',tm); tl=tl.reshape(-1,3)
    for k in np.unique(tm): T=tl[tm==k]; L.append(f'part {o.name} 0 {names.index(me.materials[k].name)} {ni} {T.size} 0'); ib.append((T+nv).astype(np.uint32).ravel()); ni+=T.size
    vb.append(D); nv+=n
with open(ROOT+'/assets/airport.bin','wb') as f: f.write(struct.pack('<II',nv,ni)); [f.write(v.tobytes()) for v in vb]; [f.write(i.tobytes()) for i in ib]
open(ROOT+'/assets/airport.txt','w').write('\n'.join(L)+'\n'); print('airport',nv,ni//3)
P.shot('/tmp/tower.png',(28,-34,16),(0,0,11),35,res=(700,800)); bpy.ops.wm.save_as_mainfile(filepath=ROOT+'/blender/airport.blend',compress=True)
