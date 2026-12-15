"""Render portfolio plates and a synchronized MP4 from recorded results only."""
from pathlib import Path
import csv
import json
import subprocess
import sys
import math
from functools import lru_cache

import numpy as np
from PIL import Image, ImageDraw, ImageFont
from matplotlib import font_manager
from routebench import OUT, ROOT, POLICIES, START, GOAL

MEDIA = ROOT/'media'
MEDIA.mkdir(exist_ok=True)
def read(name):
    return list(csv.DictReader((OUT/(name+'.csv')).open(encoding='utf8')))

stats, runs, plans = map(read, ['summary','runs','planning'])
samples = json.loads((OUT/'samples.json').read_text())
info = json.loads((OUT/'experiment.json').read_text())
sid = '4' if '4' in samples else '2'
tracks = {k:np.array(samples[sid][k]) for k in POLICIES}
case = {r['policy']:r for r in runs if r['id']==sid}
W,H = 1600,1200
BG,INK,FADE,GRID = '#08182B','#F2F7FF','#A7BED6','#29405A'
MINT,RED,BLUE,GOLD = '#57F3C0','#FF795E','#78AEFF','#FFD474'
colors = [BLUE,GOLD,MINT]


@lru_cache(None)
def font(size, style):
    filename = {'b':'segoeuib.ttf','m':'consola.ttf','r':'segoeui.ttf'}[style]
    path = Path('C:/Windows/Fonts')/filename
    if not path.exists():
        path = font_manager.findfont(font_manager.FontProperties(
            family='DejaVu Sans Mono' if style=='m' else 'DejaVu Sans',
            weight='bold' if style=='b' else 'normal'))
    return ImageFont.truetype(str(path), size)


def txt(x,y,s,size=30,color=INK,style='r',anchor='lm'):
    draw.text((x,y),str(s),font=font(size,style),anchor=anchor,fill=color)


def circle(x,y,r,c=None,edge=None,w=1):
    draw.ellipse((x-r,y-r,x+r,y+r),fill=c,outline=edge,width=w)


def line(points,c=GRID,w=2):
    draw.line(points,fill=c,width=w,joint='curve')


def header(page):
    global im,draw
    im=Image.new('RGB',(W,H),BG)
    draw=ImageDraw.Draw(im)
    line([(85,89),(100,66),(124,66),(136,48)],MINT,7)
    circle(85,89,6,MINT)
    circle(136,48,6,MINT)
    txt(159,66,'RouteBench',40,INK,'b')
    txt(1516,70,page,27,FADE,'m','rm')
    line([(84,128),(1516,128)])


def base(x0,y0,k):
    def xy(x,y):
        return x0+x*k,y0+(6-y)*k
    for i in range(25):
        x=xy(i/2,0)[0]
        line([(x,y0),(x,y0+6*k)],'#172F47' if i%2 else '#203950',1)
    for i in range(13):
        y=xy(0,i/2)[1]
        line([(x0,y),(x0+12*k,y)],'#172F47' if i%2 else '#203950',1)
    for i in range(13):
        for j in range(7):
            circle(*xy(i,j),2,'#36506B')
    for p in (START,GOAL):
        circle(*xy(*p),.16*k,BG,INK,3)
    return xy


def robot(x,y,k,c):
    circle(x,y,k*.40,None,c,2)
    circle(x,y,k*.27,BG,c,4)
    circle(x,y,k*.21,c)
    draw.polygon([(x-k*.09,y-k*.12),(x+k*.13,y),(x-k*.09,y+k*.12)],fill=BG)


def cross(x,y,k,c):
    for v in (-1,1):
        line([(x-.12*k,y+v*.12*k),(x+.12*k,y-v*.12*k)],c,6)


def cover():
    header('PYTHON    /    A* PATH PLANNING')
    txt(78,211,'Robot obstacle avoidance',99,INK,'b')
    txt(85,309,f"{info['scenes']} matched scenarios    /    {len(runs)} simulation runs    /    Measured planning time",36,FADE)
    k=106
    xy=base(164,383,k)
    tracks4=tracks['Corridor']
    ox,oy=xy(*tracks4[np.argmin(abs(tracks4[:,0]-5.6)),3:5])
    for i in range(389,1016,23):
        line([(ox,i),(ox,i+10)],RED,3)
    circle(ox,oy,47,'#532E34',RED,2)
    circle(ox,oy,k*.25,RED)
    line([(ox,oy-12),(ox,oy+12)],BG,4)
    line([(ox-9,oy+3),(ox,oy+12),(ox+9,oy+3)],BG,4)
    txt(ox+47,439,'Moving obstacle',28,RED,'b')
    for name,c in reversed(list(zip(POLICIES,colors))):
        coords = [xy(*row[1:3]) for row in tracks[name]]
        line(coords,BG,16)
        line(coords,c,9)
        if case[name]['outcome']=='contact':
            circle(*coords[-1],20,BG,c,2)
            cross(*coords[-1],90,c)
    for pos,label in [(START,'START'),(GOAL,'GOAL')]:
        x,y=xy(*pos)
        circle(x,y,14,INK)
        circle(x,y,7,BG)
        txt(x,y-51,label,25,INK,'m','mm')
    robot(*xy(*tracks4[np.argmin(abs(tracks4[:,0]-5.6)),1:3]),k,MINT)
    txt(198,442,f'CROSSING   /   {int(sid):03}',25,FADE,'m')
    txt(1398,965,'1 m grid',24,FADE,'m','rm')
    line([(84,1065),(1516,1065)])
    for i,(name,c) in enumerate(zip(POLICIES,colors)):
        x=[88,510,930][i]
        line([(x,1125),(x+53,1125)],c,8)
        txt(x+77,1122,name,34,INK,'b')
    cross(1340,1125,94,RED)
    txt(1370,1123,'Contact',29,FADE)
    im.save(MEDIA/'01-RouteBench.png')


def comparison():
    header('02   /   EXPERIMENT RESULTS')
    txt(80,219,'Which routes reached the goal?',77,INK,'b')
    txt(85,319,'Same scenarios, planner and stop rule. Only the obstacle model changes.',36,FADE)
    for x,z in zip([87,502,880,1250],['POLICY','HEAD-ON','CROSSING','ALL RUNS']):
        txt(x,439,z,28,FADE,'m')
    line([(84,481),(1516,481)])
    for i,(mode,c) in enumerate(zip(POLICIES,colors)):
        y=550+148*i
        txt(86,y,mode,44,c,'b')
        txt(88,y+54,['Current position','Position in 1.0 s','Next 1.6 s of travel'][i],27,FADE)
        for j,x in enumerate([502,880,1250]):
            r=stats[[3,6,0][j]+i]
            f=int(r['goals'])/int(r['runs'])
            txt(x,y,f"{r['goals']} / {r['runs']}",39,INK,'b')
            line([(x,y+53),(x+255,y+53)],GRID,14)
            line([(x,y+53),(x+255*f,y+53)],c,14)
    line([(84,973),(1516,973)])
    txt(86,1038,'Crossing time for successful runs',36,INK,'b')
    for i,(mode,c) in enumerate(zip(POLICIES,colors)):
        v=stats[6+i]['median_goal_s']
        txt(86+i*486,1113,mode+'   '+(f'{float(v):.2f} s' if v else 'n/a'),32,c,'b')
    txt(1515,1040,'MEDIAN   /   SIMULATED TIME',25,FADE,'m','rm')
    im.save(MEDIA/'02-Results.png')


def timing():
    header('03   /   PERFORMANCE MEASUREMENT')
    txt(80,216,'When does a new path take effect?',72,INK,'b')
    txt(87,314,'The robot follows its previous command until the measured A* time has elapsed.',34,FADE)
    c=next((r for r in plans if r['id']==sid and r['policy']=='Corridor' and
            r['applied_s'] and float(r['requested_s'])>=4), plans[0])
    ms=int(c['elapsed_ns'])/1e6
    txt(87,438,f"SCENE {int(c['id']):03}   /   {c['policy'].upper()}   /   ONE RECORDED PLAN",27,MINT,'m')
    txt(88,525,'Plan requested',34,INK,'b')
    txt(1516,525,'Route released',34,INK,'b','rm')
    line([(108,618),(1492,618)],MINT,5)
    for x in [108,1492]:
        circle(x,618,16,BG,MINT,5)
    draw.rectangle((579,573,1021,664),fill=BG)
    txt(800,611,f'{ms:.4f} ms',57,MINT,'b','mm')
    txt(87,697,f"{float(c['requested_s']):.9f} s",32,FADE,'m')
    txt(1515,697,f"{float(c['applied_s']):.9f} s",32,FADE,'m','rm')
    line([(84,795),(1516,795)])
    a=np.array([int(x['elapsed_ns']) for x in plans])/1e6
    for i,(label,z) in enumerate([('A* CALLS',f'{len(a):,}'),('MEDIAN',f'{np.median(a):.3f} ms'),
                                ('95TH PERCENTILE',f'{np.percentile(a,95):.3f} ms')]):
        txt(87+487*i,882,label,28,FADE,'m')
        txt(86+487*i,969,z,59,INK,'b')
    txt(87,1110,'Measured on one Windows PC with perf_counter_ns(). Timing varies by machine and load.',30,FADE)
    im.save(MEDIA/'03-Timing.png')


def movie():
    import imageio_ffmpeg
    fps=24
    cmd=[imageio_ffmpeg.get_ffmpeg_exe(),'-loglevel','error','-y','-f','rawvideo',
         '-pix_fmt','rgb24','-s','1600x1200','-r',str(fps),'-i','-','-an','-c:v','libx264',
         '-preset','fast','-crf','18','-pix_fmt','yuv420p','-movflags','+faststart',str(MEDIA/'RouteBench.mp4')]
    duration=max(v[-1,0] for v in tracks.values())
    with subprocess.Popen(cmd,stdin=subprocess.PIPE) as proc:
        for frame in range(math.ceil((duration+2)*fps)):
            t=min(duration,frame/fps)
            header(f'CROSSING   /   {int(sid):03}       {t:05.2f} s')
            txt(84,221,'One crossing, three decisions',73,INK,'b')
            for i,(name,c) in enumerate(zip(POLICIES,colors)):
                y=300+271*i
                txt(86,y+88,name,43,c,'b')
                a=tracks[name]
                done=t>=a[-1,0]
                k=42
                xy=base(560,y,k)
                j=np.searchsorted(a[:,0],t,side='right')
                pos=[np.interp(t,a[:,0],a[:,col]) for col in (1,2,3,4)]
                route=[xy(*r[1:3]) for r in a[:j]]+[xy(*pos[:2])]
                line(route,c,6)
                if -.1<=pos[3]<=6.1:
                    circle(*xy(*pos[2:]),.25*k,RED)
                robot(*route[-1],k,c)
                label=case[name]['outcome'].upper() if done else ('STOPPED' if a[j-1,5] else 'MOVING')
                txt(88,y+153,['Current position','1.0 s ahead','1.6 s swept path'][i],30,FADE)
                txt(1515,y+90,label,36,RED if label=='CONTACT' else c,'b','rm')
                txt(1515,y+155,f'{min(t,a[-1,0]):.2f} s',31,FADE,'m','rm')
            line([(84,1138),(1516,1138)])
            line([(84,1138),(84+1432*t/duration,1138)],MINT,4)
            proc.stdin.write(im.tobytes())
        proc.stdin.close()
        if proc.wait():
            raise RuntimeError('Video encoding failed')


if __name__ == '__main__':
    cover()
    comparison()
    timing()
    if '--video' in sys.argv:
        movie()
