import json,math,os,sys,hashlib,subprocess,time
from pathlib import Path
import numpy as np
from PIL import Image,ImageDraw,ImageFont
import mujoco
sys.path.insert(0, '/home/him1/mujoco_bc/rcm_4090_deploy')
from rcm.scene_v9 import RCMSceneV9
import imageio_ffmpeg

ROOT=Path('/home/him1/mujoco_bc/rcm_4090_deploy')
OUT=ROOT/'runs/20261127/ppt_closed_loop_video_v1'
OUT.mkdir(parents=True,exist_ok=True)
SRC=ROOT/'runs/20261127/dit_quantization_recovery_v3/candidate2'
FPS=25; W,H=1280,720
def read(p):return [json.loads(x) for x in p.read_text().splitlines()]
std=read(SRC/'standard/E08/cycles.jsonl')
near=read(SRC/'near/below_receding/cycles.jsonl')
assert len(std)==1600 and len(near)==240
font='/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'
if not Path(font).exists():font='/usr/share/fonts/truetype/droid/DroidSansFallbackFull.ttf'
F=lambda n:ImageFont.truetype(font,n)
f14,f17,f20,f24,f30,f42=(F(n) for n in (14,17,20,24,30,42))
sc=RCMSceneV9()
for rr in sc._renderers.values():rr.close()
sc._renderers={}
eye=mujoco.Renderer(sc.model,height=500,width=790)
ext=mujoco.Renderer(sc.model,height=225,width=400)
opt=mujoco.MjvOption();opt.geomgroup[:]=[0,0,1,1,1,1];opt.sitegroup[:]=0
cam=mujoco.MjvCamera();mujoco.mjv_defaultFreeCamera(sc.model,cam);cam.distance=.13;cam.azimuth=140;cam.elevation=-18
def sha(p):
 h=hashlib.sha256()
 with open(p,'rb') as f:
  for b in iter(lambda:f.read(1048576),b''):h.update(b)
 return h.hexdigest()
srcfiles=[SRC/'standard/E08/cycles.jsonl',SRC/'near/below_receding/cycles.jsonl',SRC/'checkpoint.pth']
# 1400 cycles at 4x; final 200 and full separate near episode at 1x.
frames=[('E08',min(1399,int(i*4*20/FPS))) for i in range(math.ceil(1400/20/4*FPS))]
frames += [('E08',1400+min(199,int(i*20/FPS))) for i in range(250)]
frames += [('E41',min(239,int(i*20/FPS))) for i in range(300)]
preview=os.environ.get('RCM_PREVIEW')=='1'
if preview:frames=[('E08',0),('E08',655),('E08',1599),('E41',239)]
plan=dict(fps=FPS,resolution=[W,H],source='saved closed-loop trajectory replay',segments=[
 dict(target='E08',indices='0..1399',speed='4x'),dict(target='E08',indices='1400..1599',speed='1x 10s'),
 dict(target='E41 below_receding',indices='0..239',speed='1x 12s',separate_initialization=True)],
 sources={str(x):sha(x) for x in srcfiles},nframes=len(frames))
(OUT/'render_plan.json').write_text(json.dumps(plan,indent=2,ensure_ascii=False))
ff=imageio_ffmpeg.get_ffmpeg_exe()
video=OUT/('preview.mp4' if preview else 'closed_loop_navigation.mp4')
cmd=[ff,'-y','-hide_banner','-loglevel','error','-f','rawvideo','-vcodec','rawvideo','-pix_fmt','rgb24','-s',f'{W}x{H}','-r',str(FPS),'-i','-','-an','-c:v','libx264','-threads','2','-preset','veryfast','-crf','20','-pix_fmt','yuv420p','-movflags','+faststart',str(video)]
proc=subprocess.Popen(cmd,stdin=subprocess.PIPE)
last_target=None;checked=[];started=time.time()
for fi,(target,idx) in enumerate(frames):
 rows=std if target=='E08' else near
 r=rows[idx];v=r['post'];q=np.asarray(v['state_deg_deg_mm'])*[np.pi/180,np.pi/180,.001]
 if last_target!=target:
  sc.set_target_world(np.asarray(v['target_world_mm']));cam.lookat[:]=np.asarray(v['target_world_mm'])/1000;last_target=target
 sc._apply_task_pose(q)
 if idx in (0,655,656,1399,1400,1599,239) and (target,idx) not in [(x['target'],x['index']) for x in checked]:
  diff=float(np.linalg.norm(sc.site_mm('needle_tip')-v['needle_site_world_mm'])*1000)
  assert diff<.001,(target,idx,diff)
  checked.append(dict(target=target,index=idx,tip_error_um=diff))
 oldz=sc.model.vis.map.znear;oldf=sc.model.vis.map.zfar
 sc.model.vis.map.znear=sc.eye_camera['znear_mm']*.001/sc.model.stat.extent
 sc.model.vis.map.zfar=sc.eye_camera['zfar_mm']*.001/sc.model.stat.extent
 eye.update_scene(sc.data,camera='eye_internal',scene_option=opt)
 eyeim=eye.render().copy()
 sc.model.vis.map.znear=oldz;sc.model.vis.map.zfar=oldf
 ext.update_scene(sc.data,camera=cam);extim=ext.render().copy()
 im=Image.new('RGB',(W,H),'#0b1522');im.paste(Image.fromarray(eyeim),(25,107));im.paste(Image.fromarray(extim),(855,108))
 d=ImageDraw.Draw(im)
 d.text((25,18),'神经网络闭环导航仿真',font=f30,fill='#f4f8fc')
 d.text((26,64),'MuJoCo 已记录闭环轨迹回放',font=f17,fill='#9cb2c8')
 d.rounded_rectangle((855,346,1255,605),radius=12,fill='#15283b')
 d.text((875,361),'标准目标 E08' if target=='E08' else '近场测试 E41 · 独立起点',font=f20,fill='#d3e5f2')
 d.text((875,396),'针尖三维误差',font=f17,fill='#9eb5c8')
 d.text((875,424),f"{v['true_error_um']:.2f} μm",font=f42,fill='#67e4cd')
 model=r['model_source']
 label='远场 DiT' if model=='original_v5_DiT_RF' else ('近场 DiT' if model=='fixed_noise_near_DiT_RF' else '观测历史初始化')
 d.text((875,491),'控制：'+label,font=f20,fill='#e8f2fa')
 d.text((875,525),f'周期 {idx+1} / {len(rows)}',font=f17,fill='#b8cbdc')
 d.text((875,552),f"仿真时间 {v['time_s']:.2f} s",font=f17,fill='#b8cbdc')
 mode='4× 加速回放' if target=='E08' and idx<1400 else '1× 回放'
 d.text((875,578),mode,font=f17,fill='#b8cbdc')
 d.text((26,617),'眼内视角',font=f17,fill='#d1e2f1')
 d.text((855,338),'机器人视角',font=f14,fill='#d1e2f1',anchor='lb')
 if target=='E08':
  d.text((25,651),'E08：OCT ≤ 100 μm 切换近场；最后 200 周期最大误差 13.61 μm',font=f17,fill='#b8cbdc')
 else:
  d.text((25,651),'E41：从约 50 μm 独立起步；终点误差 0.34 μm',font=f17,fill='#b8cbdc')
 d.rectangle((25,690,1255,696),fill='#294055')
 d.rectangle((25,690,25+int(1230*(fi+1)/len(frames)),696),fill='#60d4c2')
 try:proc.stdin.write(im.tobytes())
 except BrokenPipeError:raise RuntimeError('ffmpeg encoder stopped')
 if fi in (0,280,530,len(frames)-1):im.save(OUT/f'preview_{fi:04d}.png')
 if fi%50==0:(OUT/'progress.json').write_text(json.dumps(dict(frame=fi,total=len(frames),elapsed_s=time.time()-started)))
proc.stdin.close();code=proc.wait()
assert code==0,code
(OUT/('preview_verification.json' if preview else 'verification.json')).write_text(json.dumps(dict(status='rendered',checked=checked,frames=len(frames),duration_s=len(frames)/FPS,video_sha256=sha(video)),indent=2))
with open(OUT/'TEST_LOG.md','a',encoding='utf8') as f:f.write(f"\n- {time.strftime('%F %T')} replay E08 and E41; {len(frames)} frames; rendered-tip matches saved XYZ <0.001 um at {len(checked)} checked samples; output {video.name}.\n")
eye.close();ext.close();sc.close()

