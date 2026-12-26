"""Generate self-contained scene geometry; the human uses the official Gazebo Fuel actor."""
import math
from pathlib import Path
import xml.etree.ElementTree as ET

DEST = Path(__file__).resolve().parents[1]/'src/visual_guide/worlds/guide.sdf'
def sub(parent,tag,text=None,**attrs):
    child=ET.SubElement(parent,tag,attrs)
    if text is not None: child.text=str(text)
    return child
def pose(node,x=0,y=0,z=0,r=0,p=0,yaw=0):
    sub(node,'pose',f'{x} {y} {z} {r} {p} {yaw}')
def geom(parent,kind,values):
    g=sub(parent,'geometry'); q=sub(g,kind)
    for k,v in values.items(): sub(q,k,v)
def shape(link,name,kind,values,position,color,collision=True,friction=None):
    if collision:
        co=sub(link,'collision',name=name+'_collision');pose(co,*position);geom(co,kind,values)
        if friction is not None:
            ode=sub(sub(sub(co,'surface'),'friction'),'ode')
            sub(ode,'mu',friction);sub(ode,'mu2',friction)
    vi=sub(link,'visual',name=name+'_visual');pose(vi,*position);geom(vi,kind,values)
    mat=sub(vi,'material');sub(mat,'ambient',color);sub(mat,'diffuse',color)
def box(link,name,size,position,color,collision=True):
    shape(link,name,'box',{'size':' '.join(map(str,size))},position,color,collision)
def cylinder(link,name,r,l,position,color,collision=True,friction=None):
    shape(link,name,'cylinder',{'radius':r,'length':l},position,color,collision,friction)
def sphere(link,name,r,position,color,collision=True,friction=None):
    shape(link,name,'sphere',{'radius':r},position,color,collision,friction)
def model(world,name,x,y,yaw=0):
    m=sub(world,'model',name=name);pose(m,x,y,0,0,0,yaw);sub(m,'static','true')
    return sub(m,'link',name='body')
def inertia(link,mass,ix,iy,iz):
    i=sub(link,'inertial');sub(i,'mass',mass);t=sub(i,'inertia')
    for k,v in [('ixx',ix),('iyy',iy),('izz',iz),('ixy',0),('ixz',0),('iyz',0)]: sub(t,k,v)
def plugin(node,filename,name):
    return sub(node,'plugin',filename=filename,name='gz::sim::systems::'+name)

sdf=ET.Element('sdf',version='1.9')
world=sub(sdf,'world',name='visual_guide')
for filename,name in [('physics','Physics'),('user-commands','UserCommands'),('scene-broadcaster','SceneBroadcaster'),('sensors','Sensors')]:
    p=plugin(world,'gz-sim-'+filename+'-system',name)
    if name=='Sensors':sub(p,'render_engine','ogre2')
physics=sub(world,'physics',name='1ms',type='ignored')
sub(physics,'max_step_size',0.001);sub(physics,'real_time_factor',1.0)
light=sub(world,'light',type='directional',name='sun');pose(light,0,0,10)
sub(light,'cast_shadows','true');sub(light,'diffuse','0.9 0.9 0.85 1');sub(light,'specular','0.25 0.25 0.25 1');sub(light,'direction','-0.4 0.2 -1')
scene=sub(world,'scene');sub(scene,'ambient','0.65 0.65 0.65 1');sub(scene,'background','0.65 0.78 0.92 1')
ground=model(world,'ground',0,4)
box(ground,'floor',(30,30,.1),(0,0,-.05),'0.52 0.57 0.49 1')
# Ring: flat painted markers, no physical obstacles.
R=4.5; CY=4.5
for i in range(48):
    a=2*math.pi*i/48-math.pi/2
    box(ground,'path_'+str(i),(.30,.055,.005),(R*math.cos(a),CY+R*math.sin(a)-4,.004,0,0,a+math.pi/2),'0.91 0.89 0.70 1',False)
# Robot: differential-drive rectangle, two driven wheels and rear caster.
robot=sub(world,'model',name='guide_robot');pose(robot,-2.35,0,0)
base=sub(robot,'link',name='base_link');pose(base,0,0,.24)
inertia(base,5,.09,.13,.16)
box(base,'chassis',(.52,.43,.18),(0,0,0),'0.12 0.40 0.65 1')
box(base,'lid',(.49,.40,.035),(0,0,.105),'0.04 0.10 0.15 1',False)
# All sensor housing sits below lidar scan plane.
box(base,'camera_support',(.075,.075,.22),(.17,0,.21),'0.12 0.15 0.17 1',False)
box(base,'camera_housing',(.10,.12,.08),(.20,0,.34),'0.08 0.09 0.10 1',False)
cylinder(base,'scanner_support',.055,.10,(-.03,0,.19),'0.12 0.15 0.17 1',False)
cylinder(base,'scanner_body',.08,.04,(-.03,0,.39),'0.06 0.06 0.06 1',False)
cam=sub(base,'sensor',name='rgb_camera',type='camera');pose(cam,.26,0,.34)
sub(cam,'always_on','true');sub(cam,'update_rate',12);sub(cam,'topic','/camera/image_raw')
camera=sub(cam,'camera');sub(camera,'horizontal_fov',1.5708)
im=sub(camera,'image');sub(im,'width',640);sub(im,'height',480);sub(im,'format','R8G8B8')
clip=sub(camera,'clip');sub(clip,'near',.05);sub(clip,'far',30)
lidar=sub(base,'sensor',name='lidar',type='gpu_lidar');pose(lidar,0,0,.44)
sub(lidar,'always_on','true');sub(lidar,'update_rate',15);sub(lidar,'topic','/scan')
ld=sub(lidar,'lidar');scan=sub(ld,'scan');horizontal=sub(scan,'horizontal')
for k,v in [('samples',360),('resolution',1),('min_angle',-math.pi),('max_angle',math.pi)]:sub(horizontal,k,v)
rg=sub(ld,'range');sub(rg,'min',.05);sub(rg,'max',12.0);sub(rg,'resolution',.01)
for side,sign in [('left',1),('right',-1)]:
    wheel=sub(robot,'link',name=side+'_wheel');pose(wheel,0,sign*.245,.12,math.pi/2)
    inertia(wheel,.4,.002,.002,.003)
    cylinder(wheel,'tire',.12,.06,(0,0,0),'0.04 0.04 0.04 1',True,1.3)
    cylinder(wheel,'hub',.065,.065,(0,0,0),'0.67 0.68 0.70 1',False)
    joint=sub(robot,'joint',name=side+'_joint',type='revolute')
    sub(joint,'parent','base_link');sub(joint,'child',side+'_wheel')
    axis=sub(joint,'axis');sub(axis,'xyz','0 0 -1')
    limit=sub(axis,'limit');sub(limit,'lower',-1e16);sub(limit,'upper',1e16)
caster=sub(robot,'link',name='caster');pose(caster,-.205,0,.06)
inertia(caster,.15,.0003,.0003,.0003)
sphere(caster,'support_ball',.06,(0,0,0),'0.1 0.1 0.1 1',True,.02)
joint=sub(robot,'joint',name='caster_joint',type='fixed');sub(joint,'parent','base_link');sub(joint,'child','caster')
drive=plugin(robot,'gz-sim-diff-drive-system','DiffDrive')
for k,v in [('left_joint','left_joint'),('right_joint','right_joint'),('wheel_separation',.49),('wheel_radius',.12),('topic','/cmd_vel'),('odom_topic','/odom'),('odom_publish_frequency',30),('max_linear_velocity',.65),('min_linear_velocity',-.1),('max_angular_velocity',.8),('min_angular_velocity',-.8)]:sub(drive,k,v)
# Static car with collision body, glass, wheels, lights.
car=model(world,'car',2.4,-1.7)
box(car,'lower_body',(2.35,1.12,.40),(0,0,.47),'0.70 0.09 0.08 1')
box(car,'roof',(1.18,.98,.44),(-.13,0,.84),'0.27 0.38 0.45 1')
box(car,'bonnet',(.67,1.08,.10),(.82,0,.70),'0.75 0.12 0.12 1')
for x in [-.75,.75]:
    for y in [-.58,.58]:
        cylinder(car,'wheel_'+str(x)+'_'+str(y),.25,.18,(x,y,.25,math.pi/2,0,0),'0.045 0.045 0.045 1')
for y in [-.38,.38]:
    box(car,'headlight'+str(y),(.045,.23,.12),(1.19,y,.52),'0.93 0.92 0.75 1',False)
# Backpack inside circle, close to the route but clear of person.
bag=model(world,'backpack',1.50,1.70,.3)
box(bag,'main',(.37,.32,.72),(0,0,.36),'0.16 0.24 0.32 1')
box(bag,'front_pocket',(.25,.095,.34),(0,-.195,.25),'0.23 0.35 0.43 1')
for x in [-.12,.12]:
    box(bag,'strap'+str(x),(.045,.07,.51),(x,.185,.40),'0.05 0.05 0.06 1',False)
# Tree: solid collision cylinder, crown above lidar.
tree=model(world,'tree',2.50,4.0)
cylinder(tree,'trunk',.22,2.4,(0,0,1.2),'0.35 0.19 0.08 1')
sphere(tree,'crown',.95,(0,0,2.55),'0.17 0.42 0.12 1',False)
sphere(tree,'branch_crown',.55,(.55,.18,2.2),'0.25 0.54 0.17 1',False)
# Official animated human: circular trajectory at 0.34 m/s (one loop ~83 s).
actor=sub(world,'actor',name='person')
mesh='https://fuel.gazebosim.org/1.0/Mingfei/models/actor/tip/files/meshes/walk.dae'
skin=sub(actor,'skin');sub(skin,'filename',mesh);sub(skin,'scale',1.0)
animation=sub(actor,'animation',name='walk');sub(animation,'filename',mesh);sub(animation,'interpolate_x','true')
script=sub(actor,'script');sub(script,'loop','true');sub(script,'delay_start',0);sub(script,'auto_start','true')
traj=sub(script,'trajectory',id='0',type='walk',tension='0.0')
for i in range(49):
    a=2*math.pi*i/48-math.pi/2
    wp=sub(traj,'waypoint');sub(wp,'time',f'{i*2*math.pi*R/(48*.34):.5f}')
    pose(wp,round(R*math.cos(a),5),round(CY+R*math.sin(a),5),1.0,0,0,round(math.atan2(math.sin(a+math.pi/2),math.cos(a+math.pi/2)),6))
ET.indent(sdf,space='  ')
DEST.parent.mkdir(parents=True,exist_ok=True)
ET.ElementTree(sdf).write(DEST,encoding='utf-8',xml_declaration=True)
print(DEST)
