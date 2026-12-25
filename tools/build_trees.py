"""Grow four alpine trees (2 Norway spruces, beech, birch) and bake them to 8-view atlases: assets/tex/trees_c.png (colour+alpha), trees_n.png (normal). rows = spruce A, spruce B, beech, birch
Blender -b -P tools/build_trees.py [-- preview]"""
import bpy,math,sys,os,numpy as np
from mathutils import Vector
ROOT=os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)),'..')); OUT=ROOT+'/assets/tex/'; TMP=os.environ.get('TMPDIR','/tmp')+'/trees_'
CW,CH,NV,SS=320,640,8,2; R=np.random.default_rng(7)
def norm(v): return v/np.maximum(np.linalg.norm(v,axis=-1,keepdims=True),1e-9)
class Mesh:
    def __init__(s): s.v=[];s.c=[];s.n=[]
    def quads(s,p,a,b,n,c): # centre, half axes, shading normal, colour
        q=np.stack([p-a-b*.6,p+a-b*.6,p+a*.25+b,p-a*.25+b],1); s.v.append(q.reshape(-1,3)); s.n.append(np.repeat(n,4,0)); s.c.append(np.repeat(c,4,0))
    def limb(s,pts,rad,col,k=7):
        pts=np.asarray(pts,float); rad=np.asarray(rad,float)
        for i in range(len(pts)-1):
            d=norm(pts[i+1]-pts[i]); u=norm(np.cross(d,[.3,.9,.2])); w=np.cross(d,u)
            for j in range(k):
                a0,a1=j/k*2*math.pi,(j+1)/k*2*math.pi; f=lambda a:u*math.cos(a)+w*math.sin(a)
                q=np.array([pts[i]+f(a0)*rad[i],pts[i]+f(a1)*rad[i],pts[i+1]+f(a1)*rad[i+1],pts[i+1]+f(a0)*rad[i+1]]); n=np.array([f(a0),f(a1),f(a1),f(a0)]); cc=np.array(col(pts[i],a0))
                s.v.append(q);s.n.append(n);s.c.append(np.tile(cc,(4,1)))
    def build(s,name):
        v=np.concatenate(s.v);n=norm(np.concatenate(s.n));c=np.concatenate(s.c); m=bpy.data.meshes.new(name); k=len(v)//4; m.vertices.add(len(v)); m.vertices.foreach_set('co',v.astype(np.float32).ravel()); m.loops.add(len(v)); m.loops.foreach_set('vertex_index',np.arange(len(v),dtype=np.int32)); m.polygons.add(k); m.polygons.foreach_set('loop_start',np.arange(0,len(v),4,dtype=np.int32)); m.update()
        for nm,d in(('col',c),('nor',n)):
            a=m.attributes.new(nm,'FLOAT_VECTOR','POINT'); a.data.foreach_set('vector',d.astype(np.float32).ravel())
        o=bpy.data.objects.new(name,m); bpy.context.scene.collection.objects.link(o); return o,v
def spruce(seed,slim,sag):
    global R; R=np.random.default_rng(seed); M=Mesh(); H=1.; bark=lambda p,a:np.array([.10,.075,.055])*(.7+.5*R.random())
    M.limb([[0,0,z] for z in np.linspace(0,.985,14)],[.0135*(1-z)**.8+.0008 for z in np.linspace(0,.985,14)],bark)
    z=.055
    while z<.985:
        t=(z-.05)/.935; L=slim*(1-t)**.86*(1-.35*max(0,.16-t)/.16)+.002; nb=int(5+R.integers(0,4)); a0=R.random()*6.28
        for b in range(nb):
            a=a0+b/nb*6.283+R.normal()*.18; l=L*(.58+.60*R.random()); k=max(5,int(l*150)); s=np.linspace(0,1,k); out=np.array([math.cos(a),math.sin(a),0]); up0=.25*t+.05
            rise=l*(up0*s-sag*(1-t*.8)*s**1.6+.20*s**4); P=out*(s*l)[:,None]+np.array([0,0,z])+np.array([0,0,1])*rise[:,None]
            if l>.03: M.limb(P[::max(1,k//4)],np.linspace(.0022,.0006,len(P[::max(1,k//4)])),bark,4)
            side=np.array([-out[1],out[0],0])
            for sg in(-1,1,0):
                nt=k*2; u=R.random(nt)**.75*.96+.04; q=np.stack([np.interp(u,s,P[:,i]) for i in range(3)],1); tw=(l*.34*(1-u*.72)+.003)*(.6+.6*R.random(nt)); d=norm(out*(.75+.3*R.random(nt))[:,None]+side*sg*(.8+.4*R.random(nt))[:,None]+np.array([0,0,1])*(-.30-.35*R.random(nt)*(sg!=0)+(.1 if sg==0 else 0))[:,None])
                for f in(.28,.62,.95): # sprays of needles along each twig, hanging a little
                    c=q+d*(tw*f)[:,None]+np.array([0,0,-1])*(tw*f*f*.30)[:,None]+R.normal(size=(nt,3))*.0012; w=norm(np.cross(d,R.normal(size=(nt,3))*.45+[0,0,1])); rad=np.hypot(c[:,0],c[:,1])/max(L,.01); shade=np.clip(.20+.92*rad,.17,1.12)*(.80+.4*R.random(nt)); young=(f>.9)*R.random(nt)
                    col=np.stack([.040+.020*young,.072+.034*young,.030+.004*young],1)*shade[:,None]*1.12; n=norm(norm(c-np.array([0,0,z-.10]))*.8+np.array([0,0,.55])+R.normal(size=(nt,3))*.28); M.quads(c,w*(.0042+.0026*R.random(nt))[:,None],d*(tw*.24+.0035)[:,None],n,col)
        z+=.0205*(1-.45*t)*(.8+.4*R.random())
    return M
def broad(seed,kind):
    global R; R=np.random.default_rng(seed); M=Mesh(); birch=kind=='birch'
    def bark(p,a):
        if birch and p[2]<.75: return np.array([.52,.50,.46])*(.22 if R.random()<.16 else .8+.3*R.random())
        return np.array([.17,.15,.125])*(.7+.5*R.random())
    tips=[]
    def grow(p,d,l,r,lev):
        n=5; pts=[p]; q=p.copy(); dd=d.copy()
        for i in range(n):
            dd=norm(dd+R.normal(size=3)*.13+np.array([0,0,(.10 if lev<2 else -.10 if birch else .02)])); q=q+dd*l/n; pts.append(q.copy())
            if lev>=2 or (lev==1 and i>1): tips.append((q.copy(),l))
        M.limb(pts,np.linspace(r,r*.55,n+1),bark,8 if lev<2 else 4)
        if lev<4:
            m={0:9,1:6,2:4,3:3}[lev]
            for i in range(m):
                f=(.30+.70*(i+R.random()*.7)/m) if lev==0 else (.35+.65*R.random()); j=min(n-1,int(f*n)); b=pts[j]+(pts[j+1]-pts[j])*(f*n-j); a=i*2.4+R.random()*.8; e=np.array([math.cos(a),math.sin(a),0]); t=norm(d*(.55 if lev else .62)+e*(.75 if birch else .95)*(1.15-.45*f)); grow(b,t,l*(.62 if lev else .50)*(1.15-.45*f)*(.8+.4*R.random()),r*.5*(1.1-.4*f),lev+1)
    grow(np.zeros(3),np.array([.02,.01,1.]),.60 if not birch else .68,.017 if not birch else .011,0)
    T=np.array([t[0] for t in tips]); c0=T.mean(0); ext=np.abs(T-c0).max(0)+.02; per=26 if not birch else 15; P=np.repeat(T,per,0)+R.normal(size=(len(T)*per,3))*(.021 if not birch else .019)*np.array([1,1,.75 if not birch else 1.3]); P=P[P[:,2]>.12]; N=len(P); rel=(P-c0)/ext; rr=np.linalg.norm(rel,axis=1)
    n=norm(norm(rel)*.75+R.normal(size=(N,3))*.42+[0,0,.35]); a=norm(np.cross(n,R.normal(size=(N,3)))); b=np.cross(n,a); sh=np.clip(.34+.62*rr+.22*rel[:,2],.24,1.12)*(.72+.5*R.random(N)); base=np.array([.055,.088,.026]) if not birch else np.array([.075,.105,.034]); hue=R.normal(size=N)*.12
    col=base*sh[:,None]*np.stack([1+hue,np.ones(N),1-hue],1); sz=(.0062 if not birch else .0050)*(.7+.6*R.random(N)); M.quads(P,a*sz[:,None],b*(sz*1.25)[:,None],n,col); return M
atl=[np.zeros((CH*4,CW*NV,4),np.float32) for _ in(0,1)]
for row,mk in enumerate((lambda:spruce(3,.172,.46),lambda:spruce(11,.122,.66),lambda:broad(5,'beech'),lambda:broad(23,'birch'))):
    bpy.ops.wm.read_factory_settings(use_empty=True); s=bpy.context.scene; o,v=mk().build('t'); mn,mx=v.min(0),v.max(0); H=mx[2]; W=2*max(np.percentile(np.abs(v[:,0]),99.8),np.percentile(np.abs(v[:,1]),99.8)); S=max(H*1.02,W*2.04); print('ROW',row,'quads',len(v)//4,'H',H,'W',W,'fills',H/S)
    mat=bpy.data.materials.new('m'); mat.use_nodes=True; nt=mat.node_tree; nt.nodes.clear(); at=nt.nodes.new('ShaderNodeAttribute'); em=nt.nodes.new('ShaderNodeEmission'); ou=nt.nodes.new('ShaderNodeOutputMaterial'); ma=nt.nodes.new('ShaderNodeVectorMath'); ma.operation='MULTIPLY_ADD'; nt.links.new(at.outputs['Vector'],ma.inputs[0]); nt.links.new(ma.outputs[0],em.inputs[0]); nt.links.new(em.outputs[0],ou.inputs[0]); o.data.materials.append(mat)
    cam=bpy.data.objects.new('c',bpy.data.cameras.new('c')); s.collection.objects.link(cam); s.camera=cam; cam.data.type='ORTHO'; cam.data.ortho_scale=S; cam.data.clip_end=100; c=Vector((0,0,S*.5-S*.012))
    s.render.resolution_x,s.render.resolution_y=CW*SS,CH*SS; s.render.film_transparent=True; s.view_settings.view_transform='Standard'; s.render.engine='BLENDER_EEVEE'; s.eevee.taa_render_samples=8; s.render.image_settings.file_format='OPEN_EXR'; s.render.image_settings.color_mode='RGBA'; s.world=bpy.data.worlds.new('w')
    for ps in(0,1):
        at.attribute_name=('col','nor')[ps]; ma.inputs[1].default_value=(1,)*3 if ps==0 else (.5,)*3; ma.inputs[2].default_value=(0,)*3 if ps==0 else (.5,)*3
        for k in range(NV):
            a=k/NV*2*math.pi; d=Vector((math.sin(a),-math.cos(a),.12)).normalized(); cam.location=c+d*20; cam.rotation_euler=(-d).to_track_quat('-Z','Y').to_euler(); f=TMP+f'{row}{ps}{k}.exr'; s.render.filepath=f; bpy.ops.render.render(write_still=True); im=bpy.data.images.load(f,check_existing=False); im.colorspace_settings.name='Non-Color'; w,h=im.size; p=np.empty(w*h*4,np.float32); im.pixels.foreach_get(p); p=p.reshape(h,w,4); bpy.data.images.remove(im); os.remove(f)
            q=p.reshape(CH,SS,CW,SS,4).mean((1,3)); al=q[...,3:4]; rgb=np.where(al>.02,q[...,:3]/np.maximum(al,.02),0); ok=al[...,0]>=.02; mean=rgb[ok].mean(0)
            for _ in range(20):
                n=np.zeros_like(rgb); w_=np.zeros(ok.shape,np.float32)
                for dx,dy in((1,0),(-1,0),(0,1),(0,-1)): n+=np.roll(rgb*ok[...,None],(dy,dx),(0,1)); w_+=np.roll(ok.astype(np.float32),(dy,dx),(0,1))
                f_=(~ok)&(w_>0); rgb[f_]=n[f_]/w_[f_][:,None]; ok=ok|f_
            rgb[~ok]=mean
            if ps==0:
                if k==0: print('  mean colour',mean,'lum',mean@[.3,.59,.11],'cover',float(al.mean()))
                rgb=np.where(rgb<.0031308,rgb*12.92,1.055*np.maximum(rgb,1e-6)**(1/2.4)-.055)
            y0=(3-row)*CH; atl[ps][y0:y0+CH,k*CW:(k+1)*CW]=np.concatenate([np.clip(rgb,0,1),np.clip(al,0,1)],2)
for n,a in(('trees_c',atl[0]),('trees_n',atl[1])):
    i=bpy.data.images.new(n,a.shape[1],a.shape[0],alpha=True); i.colorspace_settings.name='Non-Color'; i.alpha_mode='CHANNEL_PACKED'; i.pixels.foreach_set(a.ravel()); i.filepath_raw=OUT+n+'.png'; i.file_format='PNG'; i.save()
