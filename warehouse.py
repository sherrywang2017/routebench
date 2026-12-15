"""Run in Blender 4.3 in background mode. Scene 004, Corridor, positions in metres."""
import bpy
from mathutils import Vector
import numpy as np
from math import pi, atan2, sin, cos
import json, sys, random
from pathlib import Path

root = Path(__file__).resolve().parent
out = root/'frames'
out.mkdir(exist_ok=True)
data = np.array(json.loads((root/'results/samples.json').read_text())['4']['Corridor'])
end = data[-1,0]
fps = 24
rng = random.Random(912)
bpy.ops.wm.read_factory_settings(use_empty=True)
scene = bpy.context.scene
scene.render.engine = 'CYCLES'
prefs = bpy.context.preferences.addons['cycles'].preferences
prefs.compute_device_type = 'OPTIX'
prefs.refresh_devices()
for device in prefs.devices:
    device.use = device.type=='OPTIX'
scene.cycles.device = 'GPU' if any(d.use for d in prefs.devices) else 'CPU'
scene.cycles.samples = 5
scene.cycles.max_bounces = 3
scene.cycles.use_denoising = True
scene.cycles.denoiser = 'OPTIX' if scene.cycles.device=='GPU' else 'OPENIMAGEDENOISE'
scene.render.use_persistent_data = True
scene.render.resolution_x, scene.render.resolution_y = 1600,900
scene.render.resolution_percentage = 100
scene.render.image_settings.file_format = 'PNG'
scene.render.image_settings.color_mode = 'RGB'
scene.render.image_settings.compression=12
scene.view_settings.view_transform='AgX'
scene.view_settings.look='AgX - Medium High Contrast'
scene.world=bpy.data.worlds.new('Daylight')
scene.world.use_nodes=True
scene.world.node_tree.nodes['Background'].inputs[0].default_value=(.57,.7,.94,1)
scene.world.node_tree.nodes['Background'].inputs[1].default_value=.63


def mat(name, c, metal=0., rough=.43, light=0.):
    m=bpy.data.materials.new(name)
    m.use_nodes=True
    shader=m.node_tree.nodes.get('Principled BSDF')
    color=(*c,1.)
    for key,value in [('Base Color',color),('Roughness',rough),('Metallic',metal),
                      ('Emission Color',color),('Emission Strength',light)]:
        shader.inputs[key].default_value=value
    return m


floor=mat('Satin concrete',(.33,.39,.43),rough=.68)
joint=mat('Expansion joint',(.105,.14,.16))
rubber=mat('Rubber',(.009,.013,.022),.08)
dark=mat('Graphite',(.03,.052,.076),.38)
steel=mat('Brushed aluminum',(.32,.42,.5),.68)
shell=mat('Porcelain shell',(.88,.93,.97),.16,.24)
white=mat('Paint',(.9,.92,.84))
orange=mat('Tangerine',(.99,.165,.009),.16,.29)
yellow=mat('Caution',(.99,.52,.035))
teal=mat('Jade',(.005,.46,.47),.17)
aqua=mat('Route',(.005,.80,.56),.06,.32,.48)
cyan=mat('Status LED',(.006,.86,.85),light=3.2)
amber=mat('Beacon',(1.,.13,.01),light=3.3)
glass=mat('Lidar',(.005,.035,.07),.48,.13)
card=mat('Kraft',(.54,.29,.13))
tape=mat('Tape',(.86,.63,.35))
rack=mat('Rack',(.025,.105,.21),.42)


def finish(o,m,parent=None,b=0):
    o.data.materials.append(m)
    if parent is not None:
        o.parent=parent
    if b:
        bevel=o.modifiers.new('Rolled edges','BEVEL')
        bevel.width=b
        bevel.segments=3
        bevel.harden_normals=True
        o.modifiers.new('Normals','WEIGHTED_NORMAL')
    return o


def box(x,y,z,w,d,h,m,b=0,parent=None,angle=0):
    mesh=bpy.data.meshes.new('Panel')
    mesh.from_pydata([(a*w/2,c*d/2,e*h/2) for e in (-1,1) for a,c in
                      ((-1,-1),(1,-1),(1,1),(-1,1))],[],
                     [(3,2,1,0),(4,5,6,7),(0,1,5,4),(1,2,6,5),(2,3,7,6),(3,0,4,7)])
    o=bpy.data.objects.new('Panel',mesh)
    scene.collection.objects.link(o)
    o.location=(x,y,z)
    o.rotation_euler.z=angle
    return finish(o,m,parent,b)


def disc(x,y,z,r,h,m,b=0,parent=None):
    bpy.ops.mesh.primitive_cylinder_add(vertices=64,radius=r,depth=h,location=(x,y,z))
    return finish(bpy.context.object,m,parent,b)


def label(x,y,z,s,size,m,angle=0,parent=None):
    bpy.ops.object.text_add(location=(x,y,z))
    o=bpy.context.object
    o.data.body=s
    o.data.align_x='CENTER'
    o.data.align_y='CENTER'
    o.data.size=size
    o.rotation_euler.z=angle
    return finish(o,m,parent)


def carton(x,y,z,w,d,h,parent=None):
    box(x,y,z+h/2,w,d,h,card,.009,parent)
    box(x,y,z+h+.001,w*.18,d,.003,tape,0,parent)
    box(x+w*.15,y-d*.5-.001,z+h*.6,w*.38,.002,h*.32,white,0,parent)
    for j in range(6):
        box(x+w*(.04+j*.031),y-d*.5-.003,z+h*.6,.004,.002,h*.19,dark,0,parent)


box(6,3,-.055,32,32,.10,floor)
for i in range(-4,18,2):
    box(i,3,-.005,.009,26,.002,joint)
    box(6,i,-.005,28,.009,.002,joint)
for side in (-1,1):
    x=6.72+side*.60
    for j in range(-13,24):
        box(x,j*.45,-.003,.038,.26,.002,yellow)
    for y in (2.36,3.64):
        box(6.72+side*4.05,y,-.002,6.63,.037,.002,white)
    for y in (1.86,4.14):
        box(6.72+side*.93,y,-.002,.44,.10,.002,white)
for x in [2.1,3.75,5.4,8.25,9.9]:
    for s in (-1,1):
        box(x,3+s*.075,-.001,.19,.05,.002,white,angle=-s*.9)
for y in [-.7,1.2,4.8,6.7]:
    for s in (-1,1):
        box(6.72+s*.077,y,-.001,.055,.22,.002,yellow,angle=-s*.83)
for x,s in [(1,'START'),(11,'GOAL')]:
    disc(x,3,-.001,.42,.002,teal)
    disc(x,3,.0001,.36,.001,white)
    disc(x,3,.001,.32,.001,teal)
    label(x,2.18,.001,s,.24,white)
for x in [2.8,9.9]:
    label(x,4.22,.001,'A   /   04',.43,white)
    label(x,1.85,.001,'ROUTEBENCH',.26,joint)
for y in (-1.7,6.55):
    for x in (1.30,4.1,9.4,12.2):
        box(x,y,.065,2.74,1.05,.13,rack,.025)
        for dx in (-1.32,1.32):
            for dy in (-.48,.48):
                box(x+dx,y+dy,.84,.08,.08,1.68,rack,.012)
                box(x+dx,y+dy,.14,.125,.125,.26,yellow,.018)
        for z in (.17,.93):
            box(x,y,z,2.68,.99,.084,orange,.01)
            for j in range(4):
                carton(x-.93+j*.62,y,z+.042,.57,.76,rng.uniform(.32,.62))
        for dy in (-.88,.88):
            box(x,y+dy,-.002,2.73,.041,.002,yellow)
for x in (5.45,8.04):
    for y in (-.75,5.66):
        disc(x,y,.045,.14,.09,dark,.01)
        disc(x,y,.34,.084,.63,yellow,.01)
        for z in (.24,.44):
            disc(x,y,z,.085,.082,rubber)


def unit(cargo):
    bpy.ops.object.empty_add(type='PLAIN_AXES')
    base=bpy.context.object
    base.name='Cargo cart' if cargo else 'Autonomous mobile robot'
    trim=orange if cargo else teal
    led=amber if cargo else cyan
    for side in (-1,1):
        for x in (-.105,.105):
            for r,w,m,y in [(.061,.045,rubber,.151),(.038,.005,steel,.175),(.023,.006,dark,.178)]:
                o=disc(x,side*y,.061,r,w,m,.002,base)
                o.rotation_euler.x=pi/2
    for z,w,d,h,m,b in [(.102,.399,.32,.115,rubber,.045),(.148,.406,.32,.044,trim,.018),
                        (.201,.396,.316,.099,orange if cargo else shell,.04),
                        (.257,.341,.278,.023,dark if cargo else shell,.011)]:
        box(0,0,z,w,d,h,m,b,base)
    for s in (-1,1):
        box(.02,s*.159,.206,.192,.005,.048,dark,.002,base)
        box(.065,s*.163,.207,.078,.003,.012,led,.001,base)
        for j in range(4):
            box(-.065+j*.018,s*.163,.206,.005,.003,.024,steel,.001,base)
        box(.198,s*.082,.201,.008,.061,.018,led,.003,base)
    box(.2,0,.153,.017,.118,.055,glass,.008,base)
    if cargo:
        carton(0,0,.27,.325,.268,.245,base)
        for x in (-.1,.1):
            box(x,0,.518,.017,.27,.005,dark,0,base)
            for sign in (-1,1):
                box(x,sign*.136,.392,.017,.003,.252,dark,0,base)
    else:
        for z,r,h,m in [(.28,.084,.023,dark),(.305,.074,.028,glass),(.325,.074,.012,cyan),
                        (.339,.078,.017,teal),(.349,.063,.005,dark)]:
            disc(.066,0,z,r,h,m,.002,base)
        label(-.084,0,.270,'R04',.055,dark,pi/2,base)
        disc(-.115,.076,.275,.026,.013,yellow,.002,base)
        disc(-.115,.076,.288,.018,.014,orange,.002,base)
    return base


robot,cart=unit(False),unit(True)
# Sun and softbox simulate a sunlit loading bay.
bpy.ops.object.light_add(type='SUN',location=(0,0,8))
sun=bpy.context.object
sun.rotation_euler=(.58,-.47,-.35)
sun.data.energy=2.25
sun.data.angle=.16
sun.data.color=(1.,.90,.78)
bpy.ops.object.light_add(type='AREA',location=(5,4,7))
soft=bpy.context.object
soft.data.energy=530
soft.data.shape='RECTANGLE'
soft.data.size=9
soft.data.size_y=4
bpy.ops.object.camera_add()
cam=bpy.context.object
scene.camera=cam
cam.data.lens=47
cam.data.clip_start=.03
curve=bpy.data.curves.new('Recorded path','CURVE')
curve.dimensions='3D'
curve.bevel_depth=.023
curve.bevel_resolution=2
curve.materials.append(aqua)
trail=bpy.data.objects.new('Driven route',curve)
scene.collection.objects.link(trail)
sp=curve.splines.new('POLY')
sp.points.add(len(data)-1)
for p,row in zip(sp.points,data):
    p.co=(row[1],row[2],.001,1)
lengths=np.r_[0,np.cumsum(np.linalg.norm(np.diff(data[:,1:3],axis=0),axis=1))]
curve.bevel_factor_mapping_end='SPLINE'


def pos(t):
    return np.array([np.interp(t,data[:,0],data[:,k]) for k in (1,2)])


def smooth(v):
    a=max(0,min(1,v))
    return a*a*(3-2*a)


def frame(n):
    t=min(end,max(0,(n-12)/fps))
    x,y=pos(t)
    dx,dy=pos(t+.16)-pos(t-.16)
    robot.location=(x,y,0)
    robot.rotation_euler.z=atan2(dy,dx)
    cart.location=(*[np.interp(t,data[:,0],data[:,k]) for k in (3,4)],0)
    cart.rotation_euler.z=-pi/2
    curve.bevel_factor_end=np.interp(t,data[:,0],lengths)/lengths[-1]
    widen=smooth((t-1.2)/3.2)*(1-smooth((t-8.2)/3.4))
    focus=np.mean([pos(t+z) for z in np.linspace(-.56,.76,23)],axis=0)
    look=Vector((focus[0]+.31*(1-smooth((t-11)/1.7)),focus[1]+.44*widen,.085))
    camera_angle=.60-.98*(n/360)
    radius=2.76+1.54*widen
    cam.location=look+Vector((radius*sin(camera_angle),-radius*cos(camera_angle),1.92+4.27*widen))
    cam.rotation_euler=(look-cam.location).to_track_quat('-Z','Y').to_euler()
    scene.render.filepath=str(out/f'{n:04}.png')
    bpy.ops.render.render(write_still=True)


args=sys.argv[sys.argv.index('--')+1:] if '--' in sys.argv else []
for i in (map(int,args) if args else range(int(np.ceil(end*fps))+12+30)):
    frame(i)
