from pathlib import Path
import numpy as np
import base64,zlib,json
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import matplotlib.colors as mc
import plotly.graph_objects as go
from plotly.offline import get_plotlyjs
s,b=zlib.decompress(base64.b64decode(Path('view.b64').read_bytes())).split(b'\n###\n',1)
j=json.loads(s); n=j['odom']['n']
t,x,y,z,d,ang=np.frombuffer(b[:24*n],'<f4').reshape(-1,6).T
pts=(np.frombuffer(b[24*n:],'<i2').reshape(-1,3)+.5)*.05
print(len(pts),pts.min(0),pts.max(0),np.percentile(pts,[2,25,75,98],axis=0))
Path('summary.json').write_text(json.dumps(j,indent=2),encoding='utf-8')
np.savetxt('drift.csv',np.c_[t,x,y,z,d,ang],fmt='%.6f',delimiter=',',header='seconds,dx_mm,dy_mm,dz_mm,offset_mm,rotation_deg',comments='')
np.savetxt('voxels.csv',pts,fmt='%.3f',delimiter=',',header='x_m,y_m,z_m',comments='')
plt.rcParams.update({'font.sans-serif':['Microsoft YaHei'],'axes.unicode_minus':False,'font.size':11})
fig=plt.figure(figsize=(14,9),dpi=110,facecolor='#f3f7fa')
ink='#143146';teal='#007770';muted='#476277';navy='#0b2031'
def txt(x,y,s,fs=12,c=ink,weight='normal'):
 fig.text(x,y,s,fontsize=fs,color=c,weight=weight,va='top')
txt(.04,.961,'FAST-LIO   /   静态定位与三维点云',24,ink,'bold')
txt(.04,.894,'Livox MID-360     ·     2026-12-20     ·     30 秒观测     ·     301 帧配准点云     ·     6,009 条 IMU 消息',12,muted)
a=fig.add_axes([.036,.158,.56,.671],facecolor=navy)
pal=['#537fac','#4cd5e3','#84e9a7','#fbd575','#ff9274']
cmap=mc.LinearSegmentedColormap.from_list('h',pal)
def project(a,pts,angle=-32):
 th=np.deg2rad(angle)
 xx,yy,zz=pts.T
 u=xx*np.cos(th)-yy*np.sin(th);v=xx*np.sin(th)+yy*np.cos(th)
 return u,v*.58+zz*.815,v*.815-zz*.58
u,v,w=project(a,pts)
idx=np.argsort(-w)
a.scatter(u[idx],v[idx],s=2.1,c=pts[idx,2],cmap=cmap,vmin=-1.8,vmax=1,edgecolors='none',alpha=.87)
a.scatter(0,0,marker='o',s=75,color='white',edgecolor=navy,lw=1.5)
a.set_aspect('equal',adjustable='datalim')
a.set_xticks([]);a.set_yticks([])
for sp in a.spines.values():sp.set_visible(False)
a.text(.035,.956,'斜视投影   /   5 cm 体素',va='top',color='white',transform=a.transAxes,fontsize=13)
a.text(.035,.04,'白点为定位原点，颜色表示相对高度',va='bottom',color='white',transform=a.transAxes)
cbar=fig.add_axes([.337,.192,.23,.012])
cbar.imshow(np.linspace(0,1,256)[None,:],cmap=cmap,aspect='auto');cbar.axis('off')
for X,L in [(.32,'低'),(.572,'高')]:txt(X,.208,L,10,'white')
txt(.632,.823,'静止时，位置估计变化了多少？',15,ink,'bold')
txt(.632,.765,'末帧三维偏移',11,muted);txt(.632,.727,'15.16 mm',21,teal,'bold')
txt(.815,.765,'最大三维偏移',11,muted);txt(.815,.727,'25.45 mm',21,teal,'bold')
for bottom,ys,title,colors,lim in [(.46,[(d,'三维'),(np.hypot(x,y),'水平')],'相对首帧的位置偏移（mm）',[teal,'#d8863b'],30),(.183,[(ang,'姿态')],'相对首帧的姿态变化（°）',['#3d6caa'],.6)]:
 ax=fig.add_axes([.658,bottom,.303,.154],facecolor='white')
 ax.set_title(title,loc='left',fontsize=11,color=ink,pad=10)
 for (ys1,name),col in zip(ys,colors):ax.plot(t,ys1,label=name,color=col,lw=1.55)
 ax.set_ylim(0,lim);ax.set_xlim(0,30);ax.grid(color='#dce6ec',lw=.8);ax.set_axisbelow(True)
 ax.tick_params(labelsize=9,colors=muted,length=0,pad=5)
 if bottom>.3:ax.legend(ncol=2,fontsize=9,frameon=False,loc='upper right')
 else:ax.set_xlabel('采样时间（秒）',size=10,color=muted)
 for sp in ax.spines.values():sp.set_visible(False)
txt(.04,.087,'点云来自 /cloud_registered，按静止 IMU 估计的竖直方向调平。图中保留距原点 0.25–10 m、至少有两个点的体素。',11,muted)
txt(.04,.05,'偏移为 FAST-LIO 位姿估计相对首帧的变化，未使用外部定位真值。',11,muted)
fig.savefig('FAST_LIO.png')

from pathlib import Path
import numpy as np
import plotly.graph_objects as go
p=np.loadtxt('voxels.csv',delimiter=',',skiprows=1)
colors=['#537fac','#4cd5e3','#84e9a7','#fbd575','#ff9274']
fig=go.Figure()
fig.add_trace(go.Scatter3d(x=p[:,0],y=p[:,1],z=p[:,2],mode='markers',marker=dict(size=2.1,color=p[:,2],colorscale=colors,cmin=-1.8,cmax=1,opacity=.92,colorbar=dict(title='高度 (m)',len=.57,thickness=12,x=.9)),hovertemplate='X %{x:.2f} m<br>Y %{y:.2f} m<br>Z %{z:.2f} m<extra></extra>'))
fig.add_trace(go.Scatter3d(x=[0],y=[0],z=[0],mode='markers',marker=dict(size=6,color='#fff'),hovertemplate='定位原点<extra></extra>'))
ax=dict(showbackground=False,showspikes=False,gridcolor='#2c475b',zerolinecolor='#506174',tickfont=dict(size=11))
cam=lambda x,y,z,up=dict(x=0,y=0,z=1):dict(eye=dict(x=x,y=y,z=z),up=up,projection=dict(type='orthographic'))
cams=[('斜视',cam(1.0,1.15,1.1)),('俯视',cam(0,0,2,dict(x=1,y=0,z=0))),('侧视',cam(2,0,0.1))]
fig.update_layout(template='plotly_dark',font=dict(family='Microsoft YaHei, sans-serif',color='#d6e8f2'),showlegend=False,paper_bgcolor='#0b2031',margin=dict(t=70,b=5,l=10,r=10),scene=dict(dragmode='orbit',camera=cams[0][1],aspectmode='data',xaxis=dict(title='X (m)',**ax),yaxis=dict(title='Y (m)',**ax),zaxis=dict(title='Z (m)',**ax)),updatemenus=[dict(type='buttons',direction='right',showactive=False,x=.03,xanchor='left',y=1.08,bgcolor='#16394a',bordercolor='#476277',buttons=[dict(label=k,method='relayout',args=[{'scene.camera':v}]) for k,v in cams])])
content=fig.to_html(full_html=False,include_plotlyjs=True,config={'displayModeBar':False,'scrollZoom':True,'responsive':True})
Path('FAST_LIO_3D.html').write_text("""<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1"><title>FAST-LIO 静态三维点云</title><style>body{background:#0b2031;color:#eefbfd;font:15px "Microsoft YaHei",sans-serif;margin:0}header{padding:22px 4vw 8px}h1{font-size:24px;margin:0 0 8px}p{color:#a2c1d3;margin:6px 0;line-height:1.6}main{height:calc(100vh - 160px);min-height:460px}b{color:#61daca}</style><header><h1>FAST-LIO　/　静态三维点云</h1><p><b>Livox MID-360</b>　2026-12-20　·　301 帧　·　44,033 个体素　·　5 cm 分辨率</p><p>拖动旋转，滚轮缩放。白点为定位原点，竖直方向由静止 IMU 估计。无回波区域的通行性未知。</p></header><main>"""+content+"</main></html>",encoding='utf8')

