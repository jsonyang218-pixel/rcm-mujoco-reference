"""Display every new matched family without selecting successful runs."""
import os
os.environ['MPLBACKEND']='Agg'
from common import *
import numpy as np
import matplotlib.pyplot as plt
card=read(OUT/'experiment_card.json');metrics={r['id']:r for r in read(OUT/'teacher_metrics.json')}
families=sorted({s['family'] for s in card['teacher_specs']});colors={'approaching':'#0072B2','receding':'#D55E00','stationary':'#009E73'}
fig,axes=plt.subplots(4,2,figsize=(13,14),constrained_layout=True)
for ax,fam in zip(axes.flat,families):
 for s in [x for x in card['teacher_specs'] if x['family']==fam]:
  x=np.load(OUT/'data'/s['id']/'timeseries.npz');ax.plot(np.arange(1,241),x['distance_um'],label=s['requested_incoming'],color=colors[s['requested_incoming']],alpha=.8)
 ax.set(title=fam,xlabel='Teacher cycle (50 ms)',ylabel='3D error (µm)',yscale='symlog');ax.set_yscale('symlog',linthresh=1);ax.axvspan(41,240,color='grey',alpha=.08);ax.axhline(.35,color='grey',linestyle=':',linewidth=.7);ax.grid(alpha=.2);ax.legend(fontsize=8)
fig.suptitle('All 24 training-only teacher executions; shaded cycles 41–240\nSymlog error axis: linear below 1 µm. No policy candidate.',fontsize=12)
fig.savefig(OUT/'teacher_approach_all.png',dpi=150);plt.close(fig)
fig,axes=plt.subplots(8,3,figsize=(16,22),constrained_layout=True)
for axs,fam in zip(axes,families):
 for s in [x for x in card['teacher_specs'] if x['family']==fam]:
  x=np.load(OUT/'data'/s['id']/'timeseries.npz');t=np.arange(41,241);col=colors[s['requested_incoming']]
  axs[0].plot(t,x['error_xyz_um'][-200:,0],color=col,label=s['requested_incoming'],linewidth=.8)
  axs[1].plot(t,x['error_xyz_um'][-200:,2],color=col,linewidth=.8)
  axs[2].plot(t,np.linalg.norm(x['step_xyz_um'][-200:],axis=1),color=col,linewidth=.8)
 for ax in axs:ax.set_xlabel('Teacher cycle');ax.grid(alpha=.2)
 axs[0].set_title(fam+' — X');axs[1].set_title('Z');axs[2].set_title('3D displacement / tick');axs[0].set_ylabel('tip − target (µm)');axs[1].set_ylabel('tip − target (µm)');axs[2].set_ylabel('µm');axs[0].legend(fontsize=7)
fig.suptitle('Every matched family, final 200 real teacher cycles; per-panel scales\nWorld-frame errors; surface proxy reported separately.',fontsize=13)
fig.savefig(OUT/'teacher_settling_all.png',dpi=150);plt.close(fig)
record('all_matched_teacher_plots',dict(episodes=24,plots=['teacher_approach_all.png','teacher_settling_all.png'],scope='training-only teacher executions, not learned-policy results',axes='approach symlog, settling linear per-panel scales'))
