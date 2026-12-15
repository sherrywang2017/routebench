"""Overlay synchronized telemetry on the Blender render and export H.264."""
import os
from pathlib import Path
import math
import subprocess
import imageio_ffmpeg
import numpy as np
from PIL import Image, ImageDraw
os.environ.setdefault('MPLCONFIGDIR', str(Path(__file__).resolve().parent/'.mpl'))
from showcase import MEDIA, ROOT, tracks, plans, font, BG, INK, MINT, FADE, GRID, sid

track=tracks['Corridor']
finish=track[-1,0]
fps=24
rows=[c for c in plans if c['id']==sid and c['policy']=='Corridor' and c['applied_s']]
frames=math.ceil(finish*fps)+42
if sid != '4':
    raise ValueError('Render scene 004 first')


def composite(i):
    t=min(finish,max(0,(i-12)/fps))
    x,y,a,b=[np.interp(t,track[:,0],track[:,k]) for k in (1,2,3,4)]
    gap=math.hypot(x-a,y-b)-.50
    active=[r for r in rows if float(r['applied_s'])<=t]
    view=Image.open(ROOT/'frames'/f'{i:04}.png').convert('RGB')
    screen=Image.new('RGB',(1600,900),BG)
    screen.paste(view.crop((0,84,1600,784)),(0,84))
    d=ImageDraw.Draw(screen)
    def label(x,y,text,size=31,style='b',c=INK,anchor='lm'):
        d.text((x,y),text,fill=c,font=font(size,style),anchor=anchor)
    label(44,39,'RouteBench',38,'b',MINT)
    label(285,42,'Robot obstacle avoidance',30)
    label(1550,43,'3D SIMULATION    /    CROSSING 004',26,'m',FADE,'rm')
    status='Goal reached' if t>=finish else ('Approaching' if t<3.5 else
            'Avoiding cart' if t<8.4 else 'Returning to goal')
    labels=['CORRIDOR POLICY','SIMULATION TIME','SURFACE GAP','LAST A* CALL','PLANS APPLIED']
    values=[status,f'{t:05.2f} s',f'{gap:.2f} m',
            f"{int(active[-1]['elapsed_ns'])/1e6:.3f} ms" if active else 'Waiting',
            f'{len(active)} / {len(rows)}']
    for j,x0 in enumerate([46,416,759,1062,1354]):
        label(x0,819,labels[j],23,'m',FADE)
        label(x0,860,values[j],32,'b',MINT if j==0 else INK)
    d.rectangle((0,778,1599,784),fill=GRID)
    d.rectangle((0,778,round(1599*t/finish),784),fill=MINT)
    return screen


if __name__=='__main__':
    cmd=[imageio_ffmpeg.get_ffmpeg_exe(),'-loglevel','error','-y','-f','rawvideo','-pix_fmt',
         'rgb24','-s','1600x900','-r','24','-i','-','-an','-c:v','libx264','-threads','5',
         '-crf','17','-preset','fast','-pix_fmt','yuv420p','-movflags','+faststart',
         str(MEDIA/'RouteBench-3D.mp4')]
    with subprocess.Popen(cmd,stdin=subprocess.PIPE) as proc:
        for i in range(frames):
            screen=composite(i)
            if i==180:
                screen.save(MEDIA/'04-3D-Replay.png')
            proc.stdin.write(screen.tobytes())
        proc.stdin.close()
        if proc.wait():
            raise RuntimeError('Encoder failed')
