"""Numerical plot of trained-policy14-start results; missing cases stay missing."""
from pathlib import Path
import json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

OUT=Path(__file__).resolve().parent


def main():
    source=json.loads((OUT/'evaluation14_summary.json').read_text())
    records=[r for r in source['results'] if 'terminal_xyz_abs_um' in r]
    if not records:raise RuntimeError('No actual model results to plot')
    labels=[]
    for r in records:
        kind='U' if 'upper' in r['id'] else 'P'
        radius=r['id'].split('_r')[1].split('_')[0]
        labels.append(kind+radius)
    xyz=np.asarray([r['terminal_xyz_abs_um'] for r in records])
    total=np.asarray([r['terminal_3d_error_um'] for r in records])
    np.testing.assert_allclose(np.linalg.norm(xyz,axis=1),total,atol=1e-6,rtol=0)
    plt.rcParams.update({'font.family':'Times New Roman','font.size':12,'axes.labelweight':'bold',
        'axes.spines.top':False,'axes.spines.right':False,'pdf.fonttype':42})
    fig,axes=plt.subplots(2,1,figsize=(12,7),sharex=True,gridspec_kw={'height_ratios':[1.5,1]})
    x=np.arange(len(records));colors=['#0072B2','#D55E00','#009E73']
    for a,(name,color) in enumerate(zip('XYZ',colors)):
        axes[0].bar(x+(a-1)*.24,xyz[:,a],width=.23,label=name,color=color,alpha=.85)
    axes[0].set_ylabel('Absolute XYZ error (µm)');axes[0].legend(ncol=3,frameon=False)
    colors2=['#657B91' if r['status']=='passed' else '#B54A45' for r in records]
    axes[1].bar(x,total,width=.6,color=colors2)
    axes[1].axhline(12.5,color='#B54A45',linestyle='--',linewidth=1,label='3D error limit: 12.5 µm')
    axes[1].set_ylabel('3D error (µm)');axes[1].legend(frameon=False,loc='upper right')
    axes[1].set_xticks(x);axes[1].set_xticklabels(labels,fontweight='bold')
    axes[1].set_xlabel('E41 starts: U = upper, P = plateau; number = radius (µm)')
    for ax in axes:ax.grid(axis='y',alpha=.25);ax.set_axisbelow(True)
    fig.suptitle('Trained surface-target policy: 14-start XYZ validation',fontsize=17,fontweight='bold')
    fig.text(.5,.925,f"Actual RGBD/OCT sensor · OCT scale20 µm · completed{source['completed']}/14 · physical pass{source['passed']}/14",ha='center')
    fig.text(.08,.018,'Red 3D bars denote a failed physical condition; check stopping, reversals and penetration in the report.',fontsize=10)
    fig.tight_layout(rect=[0,.04,1,.90])
    for suffix in ('png','pdf'):fig.savefig(OUT/('xyz_model14.'+suffix),dpi=210,facecolor='white')
    plt.close(fig)
    (OUT/'plot_verification.json').write_text(json.dumps(dict(status='passed',plotted_cases=len(records),missing=14-len(records),norm_consistent=True)))


if __name__=='__main__':main()
