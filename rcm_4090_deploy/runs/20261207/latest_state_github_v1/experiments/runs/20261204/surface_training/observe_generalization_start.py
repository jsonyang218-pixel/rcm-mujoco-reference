"""Two actual RGBD/OCT warm observations for evaluation only, never training."""
from evidence import ROOT,OUT,save,log,sha
import sys,os,json,gzip,pickle
import numpy as np
from pathlib import Path
os.environ.update(CUDA_VISIBLE_DEVICES='0',MUJOCO_GL='egl',MUJOCO_EGL_DEVICE_ID='0',RCM_DRIVER_VARIANT='g10')
sys.path[:0]=[str(ROOT/'runs/20261201/policy_terminal_braking_v5/implementation'),str(ROOT)]
import data_v5 as data
from rcm.scene_v9 import RCMSceneV9
from lerobot_training.eval_policy import StrictRGBDSensor,visual_servo_settings
from scripts.research.homog_replay_common import QUALITY
from surface_execution import SurfaceExecution


def main(name):
    plan=json.loads((OUT/'generalization_plan.json').read_text());spec=next(s for s in plan['cases'] if s['id']==name)
    folder=Path(spec['folder']);initial=json.loads((folder/'spec.json').read_text());world=np.asarray(initial['world_mm'])
    assert sha(initial['initial_snapshot_path'])==initial['initial_snapshot_sha256']
    with gzip.open(initial['initial_snapshot_path'],'rb') as f:snapshot=pickle.load(f)
    scene=RCMSceneV9();scene.set_target_world(world);scene.enable_motor_execution();sensor=None
    try:
        data.restore_state(scene,snapshot)
        settings=visual_servo_settings(scene);settings.update(perception_backend='strict_rgbd',rgbd_render_quality=QUALITY.copy())
        sensor=StrictRGBDSensor(scene,settings);execution=SurfaceExecution(scene);rows=[]
        for i in range(2):
            _,row=data.observe(scene,sensor,np.zeros(3),folder,i,world);rows.append(row)
            if i==0:execution.apply(execution.preview_action(np.zeros(3)))
        with (folder/'observations.jsonl').open('x') as f:
            for row in rows:f.write(json.dumps(row,default=lambda v:v.tolist())+'\n')
        log('generalization_real_sensor_warmup',dict(status='passed',id=name,observations=2,training_rows=0,truth_OCT_fallback=False))
    finally:
        if sensor:sensor.close()
        scene.close()


if __name__=='__main__':
    try:main(sys.argv[1])
    except BaseException as e:log('generalization_real_sensor_warmup_failed',dict(status='failed',id=sys.argv[1],error=repr(e)));raise
