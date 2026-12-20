"""从 live02 记录绘图；离线执行，无 ROS 依赖。"""
from pathlib import Path
import json
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Patch
from matplotlib.lines import Line2D

folder=Path(__file__).resolve().parents[1]/"records/规划_20261220/live02"
def read(name):
    return json.loads((folder/name).read_bytes())
report=read("summary.json")
q=report["pair"]
a=np.array(q["adev"][1])[:,:2]
x,y,r=q["pose"]
a=a@np.array([[np.cos(r),np.sin(r)],[-np.sin(r),np.cos(r)]])+[x,y]
t=np.array(q["tare"][1])
target=np.array(q["target"])[:2]
z=np.load(folder/"pair_terrain.npy")
ext=np.load(folder/"ext.npy")
rows=read("paths.json")
valid=[v for v in rows if v["target"] and v["tare_n"]>1]
has=np.array([len(v["tip"] or []) and np.linalg.norm(v["tip"][:2])>.01 for v in valid])
plt.rcParams.update({"font.sans-serif":["Microsoft YaHei","Noto Sans CJK SC","SimHei","DejaVu Sans"],"axes.unicode_minus":False,"font.size":10})
bg="#f4f7fa"; ink="#132f44"; muted="#436075"; navy="#0e2436"; ground="#426b78"; obs="#f0aa72"; lime="#74ffe2"; violet="#e2b6ff"
fig=plt.figure(figsize=(14,9),facecolor=bg)
def label(x,y,s,size=12,c=ink,bold=False):
    fig.text(x,y,s,fontsize=size,va="top",color=c,weight="bold" if bold else "normal")
label(.045,.966,"静态规划  /  雷达看到了什么，算法打算往哪里走？",22,ink,True)
label(.045,.901,"2026-12-20     ·     MID-360 + FAST-LIO     ·     live02     ·     仅计算路径，底盘未接入",12,muted)
def mapview(bounds,pts,xlim,ylim,title):
    ax=fig.add_axes(bounds,facecolor=navy)
    ax.set_title(title,loc="left",color=ink,pad=12,fontsize=13,weight="bold")
    ax.set_xlim(*xlim);ax.set_ylim(*ylim)
    ax.set_aspect("equal",adjustable="box")
    ax.set_axisbelow(True);ax.grid(alpha=.15)
    ax.tick_params(colors=muted,labelsize=9)
    ax.set_xlabel("地图 X（米）",color=muted); ax.set_ylabel("地图 Y（米）",color=muted)
    for sp in ax.spines.values():sp.set_visible(False)
    for m,col in [(pts[:,3]<=.15,ground),(pts[:,3]>.15,obs)]:
        ax.scatter(*pts[m,:2].T,s=3.5 if pts is z else 1.6,color=col,edgecolors="none",alpha=.8)
    ax.plot(*t[:,:2].T,"o--",color=violet,lw=1.8,ms=3.5)
    ax.plot(*a.T,color=lime,lw=3.4)
    ax.scatter(*target,marker="*",color="#fff39b",s=260,edgecolors=navy,zorder=6)
    ax.scatter(x,y,color="white",edgecolors=navy,s=85,zorder=7)
    return ax
mapview([.052,.181,.478,.63],ext,(-8.1,2.1),(-5.2,5.1),"01   扩展地形与 TARE 局部探索路线")
ax=mapview([.58,.467,.375,.345],z,(-3.3,1.3),(-1.65,1.15),"02   ADEV 最近一条多点路径 · 长约 0.78 m")
ax.text(-2.96,.58,"目标距原点约 2.73 m",color="white",fontsize=10,bbox=dict(fc=navy,ec="none",alpha=.8))
label(.58,.39,"03   目标就绪后的局部规划",13,ink,True)
label(.58,.342,"217 帧有路径     /     60 帧仅返回原点",14,"#076960",True)
ax=fig.add_axes([.582,.237,.373,.041])
tt=np.array([v["elapsed"] for v in valid])-rows[0]["elapsed"]
ax.bar(tt,np.ones_like(tt),width=.105,color=np.where(has,"#138d84","#e8733e"),linewidth=0)
ax.set_xlim(0,30.2);ax.set_ylim(0,1);ax.set_yticks([]);ax.tick_params(colors=muted)
for sp in ax.spines.values():sp.set_visible(False)
label(.58,.19,"自首条局部路径起（秒）   灰：等待目标   绿：有路径   橙：仅原点",10,muted)
ax.set_facecolor("#cbd6dd")
fig.legend(handles=[Patch(color=ground,label="低起伏点"),Patch(color=obs,label="地形高差 > 15 cm"),Line2D([],[],ls="--",c="#9851bd",label="TARE 探索路线"),Line2D([],[],lw=3,c="#009f89",label="ADEV 候选路径"),Line2D([],[],marker="*",ms=14,ls="",mfc="#ffe66a",mec=ink,label="前视目标"),Line2D([],[],marker="o",ls="",mfc="white",mec=ink,label="估计位置")],loc="lower center",bbox_to_anchor=(.5,.062),ncol=6,frameon=False,fontsize=11)
label(.047,.045,"左图使用末帧扩展地形，右图使用路径回调时的最近地形。暗区通行性未知；局部路径曾反复退回原点，末帧为单点。",10,muted)
fig.savefig(folder/"planning.png",dpi=125)
