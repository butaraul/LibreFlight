"""Poly Haven (CC0) downloads. usage: fetch_ph.py sizes|get model..."""
import json,urllib.request as u,os,sys,concurrent.futures as cf
if os.path.exists('/etc/ssl/cert.pem'): os.environ.setdefault('SSL_CERT_FILE','/etc/ssl/cert.pem') # python.org builds ship without certificates
H={'User-Agent':'sim-build/1.0'}
R=os.path.join(os.path.dirname(os.path.abspath(__file__)),'..','web','polyhaven')
J=lambda url:json.load(u.urlopen(u.Request(url,headers=H),timeout=60))
def get(url,p):
    if os.path.exists(p): return 0
    os.makedirs(os.path.dirname(p),exist_ok=True); b=u.urlopen(u.Request(url,headers=H),timeout=300).read(); open(p+'.t','wb').write(b); os.rename(p+'.t',p); return len(b)
if sys.argv[1]=='sizes':
    for m in sys.argv[2:]:
        g=J('https://api.polyhaven.com/files/'+m)['gltf']['1k']['gltf']; print(m,round(sum(v['size'] for v in g['include'].values())/1e6),'MB')
else:
    Q=[]
    for m in sys.argv[2:]:
        g=J('https://api.polyhaven.com/files/'+m)['gltf']['1k']['gltf']; Q.append((g['url'],f'{R}/{m}/{m}.gltf')); Q+=[(v['url'],f'{R}/{m}/{k}') for k,v in g['include'].items()]
    a=J('https://api.polyhaven.com/assets?t=textures')
    for w in ['aerial_grass_rock','rock_face_03','rocky_terrain_02','snow_02','asphalt_02','forrest_ground_01','aerial_rocks_02','leafy_grass','cliff_side']:
        if w not in a: print('no texture',w); continue
        f=J('https://api.polyhaven.com/files/'+w)
        for m in('Diffuse','nor_gl','Rough'):
            if m in f: Q.append((f[m]['1k']['jpg']['url'],f'{R}/tex/{w}_{m}.jpg'))
    with cf.ThreadPoolExecutor(12) as ex: print(sum(ex.map(lambda t:get(*t),Q))/1e6,'MB',len(Q),'files')
