#!/usr/bin/env python3
"""用实测扫描的首次观测时间、位姿和逐秒统计生成 Garage 展示图与回放。"""
import argparse
import csv
from functools import lru_cache
import json
from pathlib import Path
import subprocess

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from garage_cloud import read_cloud, tracks

W,H = 1920,1080
COLORS = [(50,245,216), (255,168,61)]
WHITE, MUTED = (236,247,255), (171,197,218)


@lru_cache(None)
def font(size, bold=False, number=False):
    win = Path("C:/Windows/Fonts")
    if number:
        face = win/"seguisb.ttf"
        if not face.exists():
            face = Path("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf")
    else:
        face = win/("msyhbd.ttc" if bold else "msyh.ttc")
        if not face.exists():
            face = Path("/usr/share/fonts/opentype/noto")/("NotoSansCJK-Bold.ttc" if bold else "NotoSansCJK-Regular.ttc")
    return ImageFont.truetype(str(face),size)


def project(x,y,z):
    # Oblique projection of Garage's ground level, +y right and +x down.
    return np.column_stack((960+(y-46)*11.7, 557+(x-35)*7.95-z*9.5))


class Replay:
    def __init__(self, root, scale):
        self.k = scale
        self.root = root
        self.s = json.loads((root/'summary.json').read_text(encoding='utf8'))
        with (root/'timeseries.csv').open() as f:
            self.rows = list(csv.DictReader(f))
        self.elapsed = np.array([float(row['elapsed_sim_time_sec']) for row in self.rows])
        self.duration = self.s["elapsed_sim_time_sec"]
        self.cars = [(p[:,0], project(*p[:,1:].T)*scale) for p in tracks(root)]
        cloud = read_cloud(root/'garage.ply')
        # Cut away the ceiling so the vehicles and columns remain visible.
        cloud = cloud[(cloud['z'] > -.5) & (cloud['z'] < 2.85)]
        uv = np.rint(project(*(cloud[c] for c in 'xyz'))*scale).astype(int)
        inside = (uv[:,0]>=0)&(uv[:,0]<W*scale)&(uv[:,1]>=0)&(uv[:,1]<H*scale)
        self.uv = uv[inside]
        self.time = cloud['sec'][inside]
        self.height = cloud['z'][inside]
        self.last = 0
        h,w = H*scale, W*scale
        self.points = np.zeros((h,w,3),np.uint8)
        self.blank = np.full((h,w,3),[5,13,25],dtype=np.uint8)
        for i in range(-25,120,5):
            c = (15,31,46) if i%20==0 else (9,21,34)
            for x,y in [(np.array([i,i]),np.array([-27,119])),(np.array([-8,79]),np.array([i,i]))]:
                a,b = np.rint(scale*project(x,y,0)).astype(int)
                cv2.line(self.blank,tuple(a),tuple(b),c,scale,cv2.LINE_AA)

        self.blank[:156*scale,:] = (5,13,25)
        self.blank[920*scale:,:] = (5,13,25)

    def advance(self, sec):
        end = np.searchsorted(self.time,sec,side='right')
        x,y = self.uv[self.last:end].T
        h = self.height[self.last:end]
        self.last = end
        level = np.select([h<.43,h<1.8],[0,1],2)
        np.maximum.at(self.points,(y,x,level),255)
        k = self.k
        # Distinguish floor, walls and upper edges of pillars with three tones.
        spread = cv2.GaussianBlur(self.points,(0,0),1.12*k)
        plate = cv2.addWeighted(self.points,.46,spread,.74*k*k,0)
        ink = cv2.transform(plate, np.float32([[.055,.24,.42],[.15,.41,.52],[.22,.53,.60]]))
        ink[:158*k] = 0
        ink[924*k:] = 0
        return cv2.add(self.blank,ink)

    def draw(self, sec, video=False):
        k = self.k
        im = self.advance(sec)
        pen = cv2.LINE_AA
        row = self.rows[max(0,np.searchsorted(self.elapsed,sec,side='right')-1)]
        if sec >= self.duration:
            row = self.s
        def value(field):
            return float(row[field]) if sec >= self.elapsed[0] else 0.
        halo = np.zeros((H//2,W//2,3),np.uint8)
        paths = []
        for (stamps,xy),c in zip(self.cars,COLORS):
            idx = np.searchsorted(stamps,sec)
            last = [np.interp(sec,stamps,u) for u in xy.T]
            path = np.rint(np.vstack([xy[:idx],last])).astype(np.int32)
            paths.append(path)
            cv2.polylines(halo,[path//(2*k)],False,c,5,pen)
            cv2.circle(halo,tuple(path[-1]//(2*k)),14,c,-1,pen)
        glow = cv2.GaussianBlur(halo,(0,0),6.)
        im = cv2.addWeighted(im,1,cv2.resize(glow,(W*k,H*k)),.51,0)
        for path,c in zip(paths,COLORS):
            cv2.polylines(im,[path],False,(6,23,35),8*k,pen)
            cv2.polylines(im,[path],False,c,4*k,pen)
        for path,c in zip(paths,COLORS):
            cv2.circle(im,tuple(path[0]),8*k,(5,13,25),-1,pen)
            cv2.circle(im,tuple(path[0]),8*k,c,2*k,pen)
            head = tuple(path[-1])
            cv2.ellipse(im,head,(30*k,22*k),0,0,360,c,k,pen)
            for r,col in [(13,c),(10,(5,13,25)),(6,WHITE)]:
                cv2.circle(im,head,r*k,col,-1,pen)
        img = Image.fromarray(im)
        d = ImageDraw.Draw(img)
        def txt(x,y,string,size,color=WHITE,bold=False,num=False,right=False):
            d.text((x*k,y*k),string,fill=color,font=font(size*k,bold,num),anchor='rm' if right else 'lm')
        def line(x1,y1,x2,y2,color,width=1):
            d.line((x1*k,y1*k,x2*k,y2*k),fill=color,width=width*k)
        line(84,47,120,47,COLORS[0],5)
        line(125,47,161,47,COLORS[1],5)
        txt(181,46,'GARAGE    /    LIDAR    /    16×' if video else 'GARAGE    /    LIDAR',20,MUTED,num=True)
        txt(80,103,'双车协同探索',52,bold=True)
        ov = value('overlap_ratio')
        stats = [(993,'仿真时间',f'{sec:.0f} s'),
                 (1313,'两车总路程',f"{value('distance_total_m'):,.1f} m"),
                 (1630,'观测体素并集',f"{value('union_volume_m3'):,.1f} m³"),
                 (1840,'重复观测比例',f"{ov:.1%}" if ov else '—')]
        for x,lab,num in stats:
            txt(x,46,lab,20,MUTED,right=True)
            txt(x,100,num,40,num=True,right=True)
        for x in (1052,1364,1678):
            line(x,40,x,119,(42,69,89))
        # Keep the data region free of text.
        for i,(x,c) in enumerate(zip([84,474],COLORS),1):
            dist = value(f'distance_robot_{i}_m')
            line(x,966,x+42,966,c,5)
            txt(x+60,965,['一号车','二号车'][i-1],25,c,bold=True)
            txt(x+161,964,f'{dist:.1f} m',28,num=True)
        remain = row.get('reachable')
        if row.get("finish_reason") == 'reachable_frontiers_exhausted':
            txt(1220,965,'可达区域探索完成',24,WHITE,bold=True,right=True)
        elif remain is not None and sec>=self.elapsed[0]:
            txt(1220,965,f'可达目标   {remain}',24,MUTED,right=True)
        txt(1840,965,'配准点云  /  10 cm 降采样',21,MUTED,right=True)
        if video:
            pos = int(84+1756*sec/self.duration)
            line(84,1027,1840,1027,(47,72,92),4)
            line(84,1027,pos,1027,WHITE,4)
            d.ellipse([(pos-7)*k,1020*k,(pos+7)*k,1034*k],fill=WHITE)
        else:
            line(84,1006,1840,1006,(40,65,84))
            txt(84,1037,'空心圆为起点，实心圆为记录结束时的位置',19,MUTED)
            txt(1840,1037,'GARAGE     /     ROS  +  GAZEBO',18,MUTED,num=True,right=True)
        return img


def publish(root, movie):
    poster = Replay(root,2)
    img = poster.draw(poster.duration)
    img.save(root/'garage.png')
    img.resize((1280,720), Image.Resampling.LANCZOS).save(root/'preview.jpg',quality=94,subsampling=0)
    if not movie:
        return
    import imageio_ffmpeg
    replay = Replay(root,1)
    fps = 24
    speed = 16
    cmd = [imageio_ffmpeg.get_ffmpeg_exe(),'-v','error','-n','-f','rawvideo','-pix_fmt','rgb24',
           '-s',f'{W}x{H}','-r',str(fps),'-i','-','-an','-c:v','libx264','-threads','4',
           '-pix_fmt','yuv420p','-crf','16','-preset','fast','-movflags','+faststart',str(root/'exploration.mp4')]
    with subprocess.Popen(cmd,stdin=subprocess.PIPE) as proc:
        for sec in np.arange(0,replay.duration,speed/fps):
            proc.stdin.write(replay.draw(sec,True).tobytes())
        end = replay.draw(replay.duration,True).tobytes()
        for _ in range(2*fps):
            proc.stdin.write(end)
        proc.stdin.close()
        if proc.wait():
            raise RuntimeError("视频编码失败")


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder',type=Path)
    parser.add_argument('--movie',action='store_true')
    args = parser.parse_args()
    cv2.setNumThreads(4)
    publish(args.folder,args.movie)
