import bpy,sys,math,os; sys.path.insert(0,os.path.dirname(os.path.abspath(__file__)))
from mathutils import Vector
import acload as A
def shot(path,eye,at,lens=35,res=(1100,700),samples=16,clip=.01):
    s=bpy.context.scene; c=bpy.data.objects.get('PCam') or bpy.data.objects.new('PCam',bpy.data.cameras.new('PCam'))
    if c.name not in s.collection.objects: s.collection.objects.link(c)
    c.location=eye; c.rotation_euler=(Vector(at)-Vector(eye)).to_track_quat('-Z','Y').to_euler(); c.data.lens=lens; c.data.clip_start=clip
    s.camera=c; s.render.engine='BLENDER_EEVEE'; s.render.resolution_x,s.render.resolution_y=res; s.eevee.taa_render_samples=samples; s.render.filepath=path; bpy.ops.render.render(write_still=True)
def light():
    s=bpy.context.scene; l=bpy.data.objects.new('S',bpy.data.lights.new('S','SUN')); l.data.energy=3; l.rotation_euler=(.7,.5,0.4); s.collection.objects.link(l)
    w=bpy.data.worlds.new('W'); s.world=w; w.use_nodes=True; w.node_tree.nodes['Background'].inputs[0].default_value=(.55,.65,.8,1); w.node_tree.nodes['Background'].inputs[1].default_value=.8
def wipe():
    bpy.ops.wm.read_factory_settings(use_empty=True); A._img.clear(); A._mat.clear(); light()
