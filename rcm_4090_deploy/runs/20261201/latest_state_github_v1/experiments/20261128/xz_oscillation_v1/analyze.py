"""Read-only trace diagnosis; truth is used only for offline metrics."""
import json, csv
from pathlib import Path
import numpy as np
from common import OUT, ROOT, save, sha, record
BASE=ROOT/'runs/20261128/nearfield_matched_surface_v2'
FULL=ROOT/'runs/20261127/dit_v3_generalization_v1'
def read(p): return json.loads(p.read_text())
def corr(a,b):
    return float(np.corrcoef(a,b)[0,1]) if np.std(a)>1e-10 and np.std(b)>1e-10 else None
def cross(a):
    a=np.sign(a);a=a[a!=0];return int(np.sum(a[1:]!=a[:-1]))
def stats(a):return dict(min=np.min(a,axis=0).tolist(),max=np.max(a,axis=0).tolist(),mean=np.mean(a,axis=0).tolist(),p95=np.percentile(a,95,axis=0).tolist())
def analyze(path,group):
    rr=[json.loads(x) for x in path.read_text().splitlines()];s=read(path.parent/'summary.json')
    target=np.array(s['job'].get('target_world_mm',rr[0]['post'].get('target_world_mm')))
    p=np.array([r['post']['needle_site_world_mm'] for r in rr]);pre=np.array([r['pre']['needle_site_world_mm'] for r in rr]);e=(p-target)*1000;d=np.linalg.norm(e,axis=1)
    action=np.array([r['action']['raw_deg_deg_mm'] if 'action' in r else r['event']['raw_action_deg_deg_mm'] for r in rr])
    accepted=np.array([r['action']['accepted_deg_deg_mm'] if 'action' in r else r['event']['accepted_action_deg_deg_mm'] for r in rr])
    motors=[r.get('motor_record',r.get('event',{}).get('motor_record')) for r in rr]
    task=np.array([r['pre']['state_deg_deg_mm'] for r in rr]);posttask=np.array([r['post']['state_deg_deg_mm'] for r in rr]);delta=posttask-task
    vel=np.array([r['pre']['actual_velocity_deg_deg_mm_s'] for r in rr]);octs=np.array([r['pre']['signed_OCT_mm'] for r in rr]);disp=(p-pre)*1000
    enc=np.array([r['post']['encoder_ABCE'] for r in rr]);cmd=np.array([m['quantized_target_robot_ABCE'] for m in motors]);req=np.array([m['requested_robot_ABCE'] for m in motors]);encpre=np.array([r['pre']['encoder_ABCE'] for r in rr]);scale=np.array([180/np.pi,180/np.pi,1000]);cmdtask=np.array([m['commanded_task_rad_rad_m'] for m in motors])*scale
    initial=(pre[0]-target)*1000
    phases={}
    for name,idx in [('first40',slice(0,40)),('last200',slice(-200,None)),('last100',slice(-100,None)),('previous100',slice(-200,-100))]:
        ex=e[idx];dx=disp[idx];ac=accepted[idx];de=delta[idx];po=p[idx];sp=np.linalg.norm(dx,axis=1)
        phases[name]=dict(n=len(ex),distance_um=stats(d[idx]),signed_xyz_um=stats(ex),xyz_range_um=np.ptp(ex,axis=0).tolist(),xyz_crossings=[cross(ex[:,i]) for i in range(3)],xyz_trend_um_s=[float(np.polyfit(np.arange(len(ex))*.05,ex[:,i],1)[0]) for i in range(3)],xz_correlation=corr(ex[:,0],ex[:,2]),step_um=stats(sp),zero_step_fraction=float(np.mean(sp<1e-6)),xyz_velocity_um_s=stats(dx/.05),task_velocity_deg_deg_mm_s=stats(vel[idx]),raw_action=stats(action[idx]),accepted_action=stats(ac),action_sign_crossings=[cross(ac[:,i]) for i in range(3)],actual_task_delta=stats(de),command_minus_accepted_task=stats((cmdtask-task-accepted)[idx]),command_quantization_count_error=stats((cmd-req)[idx]),encoder_delta_counts=stats((enc-encpre)[idx]),stationary_axis_fraction=np.mean((enc==encpre)[idx],axis=0).tolist(),command_C_vs_step_x_corr=corr(ac[:,2],dx[:,0]),command_C_vs_step_z_corr=corr(ac[:,2],dx[:,2]),C_action_vs_pre_z_corr=corr(ac[:,2],((pre-target)*1000)[idx,2]),C_action_vs_pre_C_velocity_corr=corr(ac[:,2],vel[idx,2]),C_action_vs_previous_action_corr=corr(ac[1:,2],ac[:-1,2]),C_action_lag1_vs_C_delta_corr=corr(ac[:-1,2],de[1:,2]),C_action_vs_C_delta_corr=corr(ac[:,2],de[:,2]),C_delta_over_action_median=float(np.median(de[np.abs(ac[:,2])>1e-5,2]/ac[np.abs(ac[:,2])>1e-5,2])) if np.any(np.abs(ac[:,2])>1e-5) else None)
        f=np.fft.rfftfreq(len(ex),.05);power=np.abs(np.fft.rfft(ex-ex.mean(0),axis=0))**2
        phases[name]['dominant_xyz_frequency_hz']=[float(f[np.argmax(power[1:,i])+1]) if np.ptp(ex[:,i])>1e-6 else None for i in range(3)]
        phases[name]['xyz_motion_direction_reversals']=[cross(dx[:,i]) for i in range(3)]
    saved_error=np.array([r['post']['true_error_um'] for r in rr]);assert np.max(abs(saved_error-d))<1e-8
    surface=read(path.parent/'surface_score.json') if (path.parent/'surface_score.json').exists() else None
    result=dict(group=group,job=path.parent.name,n=len(rr),source=str(path),source_sha256=sha(path),checkpoint=s['model_checkpoint_sha256'],target_world_mm=target.tolist(),initial_error_xyz_um=initial.tolist(),initial_distance_um=float(np.linalg.norm(initial)),endpoint_um=float(d[-1]),last200_max_um=float(d[-200:].max()),first_le20_cycle=int(np.flatnonzero(d<=20)[0]+1) if np.any(d<=20) else None,all_remaining_le20_cycle=int(np.flatnonzero(np.maximum.accumulate(d[::-1])[::-1]<=20)[0]+1) if np.any(np.maximum.accumulate(d[::-1])[::-1]<=20) else None,phases=phases,raw_accepted_max_abs=np.max(abs(action-accepted),axis=0).tolist(),actual_velocity_vs_finite_difference_max_abs=np.max(abs(np.array([r['post']['actual_velocity_deg_deg_mm_s'] for r in rr])-delta/.05),axis=0).tolist(),sensor_coordinates='camera optical target-minus-tip; see coordinate_audit.json for correctly rotated residuals',sensor_invalid=int(np.sum(octs[:,3]<.5)),motor_tau_s=sorted(set(m['tau_s'] for m in motors)),initial_outside=s.get('metrics',{}).get('initial_was_outside_posterior_proxy'),outside_fraction=surface['post_50ms']['outside_posterior_proxy_samples']/len(rr) if surface else None,target_surface=surface['post_50ms']['target'] if surface else None)
    if group=='near':
        latency=np.array([r['action']['inference_wall_ms'] for r in rr]);result.update(inference_wall_ms=stats(latency),over50ms_fraction=float(np.mean(latency>50)),dt_max_error=float(np.max(abs(np.array([r['time_after_s']-r['time_before_s'] for r in rr])-.05))))
        sub=np.load(path.parent/'g10_inner_25_steps.npz')['tip_world_mm'];result['inner_endpoint_max_error_um']=float(np.max(abs(sub[:,-1]-p))*1000)
    out=OUT/group/path.parent.name;out.mkdir(parents=True,exist_ok=True)
    np.savez_compressed(out/'timeseries.npz',time_s=np.arange(1,len(rr)+1)*.05,error_xyz_um=e,distance_um=d,position_world_mm=p,step_xyz_um=disp,velocity_xyz_um_s=disp/.05,action=action,accepted=accepted,actual_task_delta=delta,pre_velocity=vel,encoder=enc,command_counts=cmd,requested_counts=req,signed_OCT_mm=octs)
    save(out/'metrics.json',result)
    return result
if __name__=='__main__':
    save(OUT/'task_status.json',dict(status='diagnosing',policy_changes=0,training_updates=0))
    allrows=[]
    for group,folder in [('near',BASE/'dit/tasks'),('full',FULL/'tasks')]:
        rows=[analyze(p,group) for p in sorted(folder.glob('*/cycles.jsonl'))];assert len(rows)==20
        allrows+=rows
        record('offline_trace_metrics_'+group,dict(episodes=len(rows),source=str(folder),metrics=str(OUT/group),checkpoint=rows[0]['checkpoint'],seeds=[1926112701,1926112702],truth_offline_only=True))
    save(OUT/'all_metrics.json',allrows)
    flat=[]
    for r in allrows:
        m=r['phases']['last200'];flat.append(dict(group=r['group'],job=r['job'],initial_um=r['initial_distance_um'],endpoint_um=r['endpoint_um'],last200_max_um=r['last200_max_um'],x_range_um=m['xyz_range_um'][0],z_range_um=m['xyz_range_um'][2],x_crossings=m['xyz_crossings'][0],z_crossings=m['xyz_crossings'][2],step_mean_um=m['step_um']['mean'],step_max_um=m['step_um']['max'],xz_corr=m['xz_correlation'],C_action_step_z_corr=m['command_C_vs_step_z_corr'],outside_fraction=r['outside_fraction'],initial_outside=r['initial_outside']))
    with (OUT/'per_episode.csv').open('w') as f:
        w=csv.DictWriter(f,fieldnames=list(flat[0]));w.writeheader();w.writerows(flat)
    print(json.dumps(flat,indent=2))
