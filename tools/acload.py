"""AC3D + FlightGear model-xml loader for Blender. Result axes: x aft, y right, z up (metres)."""
import bpy, os, math, shlex, re
import xml.etree.ElementTree as ET
from mathutils import Matrix, Vector
ROOT=os.path.abspath(os.path.join(os.path.dirname(__file__),'..','web','fgf16'))
_img={}
ALIAS=[]      # [(regex, folder)] maps Aircraft/<name>/ to a local folder
NOROOT=False  # leave out the top file's own offset (its sub-models are already in the same frame)
def num(t,d=0.0):
    t=(t or '').strip().replace(',','.')
    try: return float(t) if t else d
    except ValueError:
        m=re.match(r'[-+]?\d*\.?\d+',t); print('ODD NUMBER',t); return float(m.group()) if m else d
SKIP=None     # regex of sub-model files to leave out
def image(p):
    if p not in _img:
        _img[p]=bpy.data.images.load(p) if os.path.exists(p) else None
        if _img[p] is None: print('NOTEX',p)
    return _img[p]
_mat={}
def material(m,tex):
    k=(m['name'],tuple(m['rgb']),m['trans'],tex)
    if k in _mat: return _mat[k]
    M=bpy.data.materials.new((os.path.basename(tex).split('.')[0]+'|' if tex else '')+m['name']); M.use_nodes=True
    M['tex']=tex or ''; M['trans']=m['trans']; M['emis']=max(m['emis']); M['spec']=max(m['spec']); M['rgb']=m['rgb']
    b=M.node_tree.nodes['Principled BSDF']; b.inputs['Base Color'].default_value=(*[c**2.2 for c in m['rgb']],1); b.inputs['Roughness'].default_value=.5
    if m['trans']>0: b.inputs['Alpha'].default_value=1-m['trans']
    im=image(tex) if tex else None
    if im:
        t=M.node_tree.nodes.new('ShaderNodeTexImage'); t.image=im
        M.node_tree.links.new(t.outputs['Color'],b.inputs['Base Color'])
        if im.depth in(32,64) : M.node_tree.links.new(t.outputs['Alpha'],b.inputs['Alpha'])
    _mat[k]=M; return M
def load_ac(path,T=Matrix(),prefix='',coll=None):
    L=open(path,errors='replace').read().split('\n'); i=1; mats=[]; objs=[]; d=os.path.dirname(path)
    coll=coll or bpy.context.scene.collection
    def parse_obj(i,off,anc=()):
        o={'name':'','v':[],'s':[],'tex':None,'rep':(1,1),'to':(0,0),'crease':45.0,'type':L[i].split()[1]}; i+=1; loc=Vector((0,0,0)); rot=None
        while i<len(L):
            w=L[i].split()
            if not w: i+=1; continue
            c=w[0]
            if c=='name': o['name']=L[i].split('"')[1] if '"' in L[i] else w[1]
            elif c=='texture' : o['tex']=o['tex'] or os.path.normpath(os.path.join(d,L[i].split('"')[1]))
            elif c=='texrep': o['rep']=(float(w[1]),float(w[2]))
            elif c=='texoff': o['to']=(float(w[1]),float(w[2]))
            elif c=='crease': o['crease']=float(w[1])
            elif c=='loc': loc=Vector(map(float,w[1:4]))
            elif c=='rot': r=list(map(float,w[1:10])); rot=Matrix((r[0:3],r[3:6],r[6:9])).transposed()
            elif c=='data': i+=1
            elif c=='numvert':
                n=int(w[1])
                for k in range(n): 
                    i+=1; o['v'].append(Vector(map(float,L[i].split()[:3])))
            elif c=='numsurf': pass
            elif c=='SURF': fl=int(w[1],16); mi=0
            elif c=='mat': mi=int(w[1])
            elif c=='refs':
                n=int(w[1]); R=[]
                for k in range(n):
                    i+=1; a=L[i].split(); R.append((int(a[0]),float(a[1]),float(a[2])))
                o['s'].append((fl,mi,R))
            elif c=='kids':
                n=int(w[1]); i+=1
                M=off@Matrix.Translation(loc)@(rot.to_4x4() if rot else Matrix())
                emit(o,M,anc)
                for k in range(n):
                    while i<len(L) and not L[i].startswith('OBJECT'): i+=1
                    if i>=len(L): return i
                    i=parse_obj(i,M,anc+(o['name'],))
                return i
            i+=1
        return i
    def emit(o,M,anc=()):
        if not o['v'] or not o['s']: return
        vs=[M@v for v in o['v']]; vs=[T@Vector((v.x,-v.z,v.y)) for v in vs]
        F=[];uv=[];mi=[];sm=[];used={}
        for fl,m,R in o['s']:
            if fl&15 or len({r[0] for r in R})<3 or len(R)<3: continue
            F.append([r[0] for r in R]); uv+= [(r[1]*o['rep'][0]+o['to'][0],r[2]*o['rep'][1]+o['to'][1]) for r in R]
            mi.append(used.setdefault(m,len(used))); sm.append(bool(fl&16))
        if not F: return
        me=bpy.data.meshes.new(o['name']); me.from_pydata(vs,[],F)
        if len(me.loops)!=len(uv): print('LOOP MISMATCH',o['name'])
        U=me.uv_layers.new(name='UV'); U.data.foreach_set('uv',[c for t in uv for c in t])
        for m in used: me.materials.append(material(mats[m],o['tex']))
        me.polygons.foreach_set('material_index',mi); me.polygons.foreach_set('use_smooth',sm)
        me.validate(clean_customdata=False); me.set_sharp_from_angle(angle=math.radians(min(o['crease'],60)))
        ob=bpy.data.objects.new(prefix+o['name'],me); ob['src']=os.path.basename(path); ob['path']=path; ob['ac']=o['name']; ob['anc']='|'.join(anc); coll.objects.link(ob); objs.append(ob)
    while i<len(L):
        if L[i].startswith('MATERIAL'):
            w=shlex.split(L[i]); g=lambda k:list(map(float,w[w.index(k)+1:w.index(k)+4]))
            mats.append(dict(name=w[1],rgb=g('rgb'),emis=g('emis'),spec=g('spec'),trans=float(w[w.index('trans')+1]))); i+=1
        elif L[i].startswith('OBJECT'): i=parse_obj(i,Matrix())
        else: i+=1
    return objs
def offs(m):
    o=m.find('offsets')
    if o is None: return Matrix()
    f=lambda k:num(o.findtext(k))
    return Matrix.Translation((f('x-m'),f('y-m'),f('z-m')))@Matrix.Rotation(math.radians(-f('heading-deg')),4,'Z')@Matrix.Rotation(math.radians(f('pitch-deg')),4,'Y')@Matrix.Rotation(math.radians(f('roll-deg')),4,'X')
import re
def res(p,d):
    p=p.strip()
    p=p.replace('\\','/'); C=[os.path.join(d,p),p.replace('Aircraft/f16/',ROOT+'/')]+[re.sub(a,lambda m:b+'/',p) for a,b in ALIAS]
    for q in C:
        if os.path.exists(q): return os.path.normpath(q)
import re
def anims(r,T):
    """[(names or None, dict)] in file order (first = outermost)"""
    out=[]; R3=T.to_3x3()
    for a in r.findall('animation'):
        t=(a.findtext('type') or '').strip()
        if t not in('rotate','translate','textranslate','spin'): continue
        def g(k,d=0.0):
            try: return float((a.findtext(k) or '').strip() or d)
            except ValueError: return d
        pr=(a.findtext('property') or '').strip()
        if not pr: continue
        c=a.find('center'); x=a.find('axis'); v=lambda n,ks:Vector([num(n.findtext(k)) for k in ks])
        C=v(c,('x-m','y-m','z-m')) if c is not None else Vector(); X=Vector((1,0,0))
        if x is not None:
            if x.find('x1-m') is not None:
                p1=v(x,('x1-m','y1-m','z1-m')); p2=v(x,('x2-m','y2-m','z2-m')); X=(p2-p1).normalized(); C=(p1+p2)/2 if t!='translate' else C
            else: X=v(x,('x','y','z')); X=X.normalized() if X.length>0 else X
        tab=[(num(e.findtext('ind')),num(e.findtext('dep'))) for e in a.findall('interpolation/entry')]
        d=dict(t={'rotate':'rot','spin':'rot','translate':'trans','textranslate':'tex'}[t],p=pr,f=g('factor',1.0),o=g('offset-deg') if t=='rotate' else g('offset-m'),
            lo=g('min-deg',-1e9) if t=='rotate' else g('min-m',-1e9), hi=g('max-deg',1e9) if t=='rotate' else g('max-m',1e9),
            c=list(T@C if t!='textranslate' else C),a=list((R3@X).normalized() if t!='textranslate' and X.length>0 else X),tab=tab,step=g('step'),scroll=g('scroll'))
        n=[re.sub(r'\s+',' ',q.text.strip()) for q in a.findall('object-name') if q.text]
        out.append((n or None,d))
    return out
def load_xml(p,T=Matrix(),pre='',skip=(),depth=0,reg=None):
    """reg: dict object-> list of anims (outer..inner)"""
    out=[]; reg={} if reg is None else reg; r=ET.parse(p).getroot(); d=os.path.dirname(p); own={}
    main=None; a=r.findtext('path'); T0=T if NOROOT and depth==0 else T@offs(r)
    if a:
        q=res(a,d); main=q
        if q and q.endswith('.ac'):
            for o in load_ac(q,T0,pre): own.setdefault(o.name[len(pre):].rsplit('.0',1)[0] if False else o['ac'],[]).append(o); out.append(o)
        elif q and q.endswith('.xml'): out+=load_xml(q,T0,pre,skip,depth+1,reg)
    for m in r.findall('model'):
        n=(m.findtext('name') or '').strip(); a=m.findtext('path')
        if (a and SKIP and re.search(SKIP,a)) or n in skip: continue
        q=a and res(a,d)
        if not q or n in skip:
            if not q: print('MISSING',n,a)
            continue
        Ts=T0 if depth else T; k=load_ac(q,Ts@offs(m),n+'.') if q.endswith('.ac') else load_xml(q,Ts@offs(m),n+'.',skip,depth+1,reg)
        own.setdefault(n,[]).extend(k); out+=k
    A=anims(r,T0)
    for o in out:
        # an animation on a group also moves everything inside it; outer groups come first
        G=(o.get('anc') or '').split('|') if main and o.get('path')==main else []
        L=[]
        for names,an in A:
            if names is None: L.append((-1,an)); continue
            if any(o in own.get(n,()) for n in names): L.append((999,an)); continue
            h=[G.index(n) for n in names if n and n in G]
            if h: L.append((min(h),an))
        L.sort(key=lambda z:z[0]); L=[z[1] for z in L]
        reg[o.name]=L+reg.get(o.name,[])
    return out
