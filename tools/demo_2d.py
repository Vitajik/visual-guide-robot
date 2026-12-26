"""Offline closed-loop check of the actual controller, with idealized sensors.
NOT Gazebo, NOT YOLO. No dependencies other than Python. Writes CSV and SVG.
"""
import csv
import math
import sys
from pathlib import Path
from collections import Counter
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src/visual_guide'))
from visual_guide.control import Controller, summarize_scan, target_from_box, wrap

R=4.5
OBSTACLES=[(2.4,-1.7,1.2,'car'),(1.50,1.70,.25,'backpack'),(2.5,4.0,.22,'tree')]
DT=.1

def cast_ray(x,y,angle,obstacles):
    dx,dy=math.cos(angle),math.sin(angle)
    nearest=float('inf')
    for ox,oy,r,_ in obstacles:
        px,py=ox-x,oy-y
        along=px*dx+py*dy
        perp2=px*px+py*py-along*along
        if along<0 or perp2>r*r: continue
        d=along-math.sqrt(max(0,r*r-perp2))
        if d>=0: nearest=min(nearest,d)
    return nearest

def run(name, duration=84, obstacles=OBSTACLES, lose_at=None, stationary=False):
    c=Controller()
    x,y,yaw=-2.35,0,0
    history=[]
    collided=False
    for i in range(round(duration/DT)):
        now=i*DT
        a=-math.pi/2+(0 if stationary else now*.34/R)
        px,py=R*math.cos(a),R+R*math.sin(a)
        camx,camy=x+.26*math.cos(yaw),y+.26*math.sin(yaw)
        d=math.hypot(px-camx,py-camy)
        angle=wrap(math.atan2(py-camy,px-camx)-yaw)
        target=None
        occluded=cast_ray(camx,camy,yaw+angle,obstacles)<d-.15
        if abs(angle)<.78 and not occluded and (lose_at is None or now<lose_at):
            # Ideal pinhole image bounding box, same function used by ROS node.
            fx=320
            cx=320-fx*math.tan(angle)
            bh=min(480,fx*1.7/max(.15,d*math.cos(angle)))
            target=target_from_box((cx-bh*.14,240-bh/2,cx+bh*.14,240+bh/2),640,480,.95)
        raw=[cast_ray(x,y,yaw-math.pi+k*2*math.pi/180,obstacles) for k in range(180)]
        scan=summarize_scan(raw,-math.pi,2*math.pi/180)
        cmd=c.step(target,scan,yaw,now,DT)
        yaw=wrap(yaw+cmd.w*DT)
        x+=cmd.v*math.cos(yaw)*DT
        y+=cmd.v*math.sin(yaw)*DT
        clearance=min((math.hypot(x-ox,y-oy)-r-.36 for ox,oy,r,_ in obstacles),default=100)
        collided|=clearance<0
        history.append(dict(time=round(now,2),robot_x=x,robot_y=y,person_x=px,person_y=py,
                            gap=math.hypot(px-x,py-y),clearance=clearance,v=cmd.v,w=cmd.w,
                            state=cmd.state,error=cmd.error))
    out=ROOT/'demo_results';out.mkdir(exist_ok=True)
    with (out/(name+'.csv')).open('w',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=history[0].keys()); writer.writeheader();writer.writerows(history)
    print(name, 'states:',dict(Counter(h['state'] for h in history)),
          'min clearance:',round(min(h['clearance'] for h in history),2),
          'last error:',history[-1]['error'] or 'none',
          'collision:',collided,'max gap:',round(max(h['gap'] for h in history),2))
    return history, collided

def plot(history):
    # Editable vector plot of actual recorded numerical simulation.
    def xy(x,y): return f'{420+x*55:.1f},{610-y*55:.1f}'
    svg=['<svg xmlns="http://www.w3.org/2000/svg" width="840" height="730" viewBox="0 0 840 730">',
         '<rect width="840" height="730" fill="#ffffff"/>',
         '<text x="35" y="40" font-family="sans-serif" font-size="24" font-weight="bold">Offline controller simulation</text>',
         '<text x="35" y="65" font-family="sans-serif" font-size="14" fill="#555">Idealized camera / lidar — not a Gazebo or YOLO run</text>']
    for i in range(-6,7):
        x=420+i*55;svg.append(f'<path d="M{x} 90V650" stroke="#e5e7eb"/>')
    for i in range(0,10):
        y=610-i*55;svg.append(f'<path d="M90 {y}H750" stroke="#e5e7eb"/>')
    for ox,oy,r,name in OBSTACLES:
        u,v=xy(ox,oy).split(',')
        svg.append(f'<circle cx="{u}" cy="{v}" r="{r*55}" fill="#b5bdc8" stroke="#6b7280"/>')
        svg.append(f'<text x="{float(u)+r*55+6}" y="{v}" font-size="14" font-family="sans-serif">{name}</text>')
    for keys,color in [(('person_x','person_y'),'#2563eb'),(('robot_x','robot_y'),'#dc2626')]:
        pts=' '.join(xy(h[keys[0]],h[keys[1]]) for h in history)
        svg.append(f'<polyline points="{pts}" fill="none" stroke="{color}" stroke-width="3"/>')
    for x,label,col in [(35,'Person path','#2563eb'),(240,'Robot path','#dc2626')]:
        svg.append(f'<path d="M{x} 690h30" stroke="{col}" stroke-width="4"/><text x="{x+40}" y="695" font-size="15" font-family="sans-serif">{label}</text>')
    svg.append('</svg>')
    (ROOT/'demo_results'/'trajectory.svg').write_text('\n'.join(svg))

if __name__=='__main__':
    history,collision=run('circle')
    plot(history)
    loss,_=run('loss',duration=35,obstacles=[],lose_at=3)
    blocked,blocked_collision=run('front_obstacle',duration=10,obstacles=[(-1.35,.35,.20,'test obstacle')],stationary=True)
    assert not collision, 'Collision in idealized circle demo'
    assert history[-1]['state'] == 'FOLLOW', 'Circle tracking did not complete'
    assert max(h['gap'] for h in history) < 4.0, 'Robot fell behind'
    assert any(h['state']=='AVOID' for h in history), 'Avoidance did not activate'
    assert loss[-1]['state']=='ERROR' and '360' in loss[-1]['error']
    assert any(h['state']=='AVOID' for h in blocked) and not blocked_collision
    print('Offline scenario checks passed.')
