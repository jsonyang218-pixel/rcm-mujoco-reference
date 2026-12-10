"""Opt-in task-local continuous simulation. Never emits robot/handle messages."""
import math
import numpy as np
import mujoco

UNIT=np.array([np.pi/180,np.pi/180,.001])
LIMIT=np.array([.2,.1,.03])
EXECUTION_ID='software-continuous-native-preserve-pending/v1'
MEASUREMENT_ID='realized-native-difference/v2'

class FineExecution:
    def __init__(self,scene,*,software_only=False):
        if software_only is not True:raise ValueError('Explicit software_only=True required')
        self.scene=scene; backend=scene.motor_execution.backend
        self.kin=backend.kin
        self.native=np.array(backend._native,dtype=float)
        self.target=np.array(backend._target_native,dtype=float)
        self.speed=np.array(backend.speed_limits)
        self.tau=backend.tau_s;self.time=scene.motor_execution.time_s
        assert self.tau==.04 and scene.motor_execution.control_period_s==.05 and scene.motor_execution.integration_step_s==.002
        self.last_velocity=np.zeros(3)
        self.last_requested_velocity=np.zeros(3)

    def counts(self,native):
        return np.array([native[0]*200000/360,self.kin.b_distance_from_alpha(native[1])*self.kin.ENCODER_COUNTS_PER_MM,native[2]*self.kin.ENCODER_COUNTS_PER_MM])

    def from_task(self,q):
        counts=self.scene.encoders(q)
        return np.array([counts[0]*360/200000,self.kin.b_alpha_from_robot_encoder(counts[1]),counts[2]/self.kin.ENCODER_COUNTS_PER_MM])

    def pose(self,native):
        """Exact same linkage/presentation, bypass ONLY integer count coercions."""
        s=self.scene;driver=s.scene
        phi,alpha,cmm=native;counts=self.counts(native)
        q=s.task_from_encoders(counts,reference_task=s.current_task())
        s._ref.set_task(q)
        b=math.radians(alpha-driver.alpha0)
        positions={'A':-math.radians(phi),'B':b,'C':-(cmm-14)*.001,
            'rear_pitch':b,'upper_counter_pitch':-b,'lower_counter_pitch':-b,
            'silver_B_linear':(counts[1]-driver.silver_zero)/self.kin.ENCODER_COUNTS_PER_MM*.001*driver.silver_gain}
        for name,value in positions.items():
            jid=s.model.joint(name).id;lo,hi=s.model.jnt_range[jid]
            if not lo-1e-10<=value<=hi+1e-10:raise ValueError(name+' outside unchanged source range')
        for name,value in positions.items():s.data.qpos[s.model.jnt_qposadr[s.model.joint(name).id]]=value
        s.data.qvel[:]=0;mujoco.mj_forward(s.model,s.data)
        return q

    def step(self,action,measure):
        action=np.asarray(action,dtype=float)
        if action.shape!=(3,) or not np.isfinite(action).all() or np.any(abs(action)>LIMIT):raise ValueError('Invalid terminal action')
        desired=self.scene.validate_task(self.scene.current_task()+action*UNIT)
        pending_before=self.target.copy(); new=self.from_task(desired)
        new=np.where(action==0,self.target,new)
        self.scene.validate_task(self.scene.task_from_encoders(self.counts(new),reference_task=desired))
        self.target=new
        before=self.native.copy();samples=[];weight=-math.expm1(-.002/self.tau)
        for _ in range(25):
            previous=self.native.copy();oldxyz=self.scene.site_mm('needle_tip').copy()
            shift=np.clip((self.target-self.native)*weight,-self.speed*.002,self.speed*.002)
            self.native+=shift;self.time+=.002
            self.last_requested_velocity=shift/.002
            self.last_velocity=(self.native-previous)/.002
            self.pose(self.native)
            xyz=self.scene.site_mm('needle_tip').copy()
            sample=dict(time_s=self.time,native=self.native.copy(),target_native=self.target.copy(),
                virtual_fractional_counts=self.counts(self.native),world_mm=xyz,
                commanded_world_mm=self.forward(self.target),native_velocity_deg_deg_mm_per_s=self.last_velocity.copy(),
                requested_native_velocity_deg_deg_mm_per_s=self.last_requested_velocity.copy(),
                realized_native_velocity_deg_deg_mm_per_s=self.last_velocity.copy(),
                xyz_velocity_mm_per_s=(xyz-oldxyz)/.002,**measure())
            samples.append(sample)
        return dict(execution_contract=EXECUTION_ID,action_deg_deg_mm=action,zero_axes_preserve_pending=(action==0),
            pending_before_native=pending_before,target_native=self.target.copy(),actual_before_native=before,actual_after_native=self.native.copy(),
            duration_s=.05,integration_steps=25,tau_s=self.tau,software_only=True,hardware_command_sent=False),samples

    def forward(self,native):
        phi,alpha,cmm=native;phi=math.radians(phi);theta=math.radians(alpha+22)
        axis=np.array([math.sin(theta)*math.sin(phi),math.cos(theta),math.sin(theta)*math.cos(phi)])
        return self.scene.robot_to_world((cmm-10)*axis)
