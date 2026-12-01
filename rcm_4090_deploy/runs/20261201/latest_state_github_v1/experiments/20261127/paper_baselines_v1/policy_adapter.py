"""Paper method adapters: official policy losses/samplers, task RGB+OCT/motion interface."""
import sys,copy
from pathlib import Path
from common import *
sys.path[:0]=[str(OUT/'deps'),str(OUT/'upstream/diffusion_policy-5ba07ac6661db573af695b419a7947ecb704690f'),str(OUT/'upstream/FlowPolicy-86d10c14972b4eab083abec9026749c340f8e5ed/FlowPolicy')]
import torch
import numpy as np
from torch import nn
from torchvision import models
from PIL import Image
from diffusion_policy.model.vision.multi_image_obs_encoder import MultiImageObsEncoder
from diffusion_policy.model.common.normalizer import LinearNormalizer,SingleFieldLinearNormalizer
from diffusion_policy.policy.diffusion_unet_image_policy import DiffusionUnetImagePolicy
from diffusers.schedulers.scheduling_ddpm import DDPMScheduler
META=dict(action=dict(shape=[3]),obs=dict(rgb=dict(shape=[3,84,84],type='rgb'),lowdim=dict(shape=[10],type='low_dim')))
def image(rgb):
 return torch.from_numpy(np.asarray(Image.fromarray(np.asarray(rgb,dtype=np.uint8)).resize((84,84),Image.Resampling.BILINEAR)).copy()).permute(2,0,1).float()/255.
def encoder():
 resnet=models.resnet18(weights=None);resnet.fc=nn.Identity()
 return MultiImageObsEncoder(shape_meta=META,rgb_model=resnet,crop_shape=(76,76),random_crop=True,use_group_norm=True,imagenet_norm=True)
def make(method):
 if method=='diffusion_policy':
  policy=DiffusionUnetImagePolicy(shape_meta=META,noise_scheduler=DDPMScheduler(num_train_timesteps=100,beta_start=.0001,beta_end=.02,beta_schedule='squaredcos_cap_v2',variance_type='fixed_small',clip_sample=True,prediction_type='epsilon'),obs_encoder=encoder(),horizon=16,n_action_steps=1,n_obs_steps=2,num_inference_steps=100,diffusion_step_embed_dim=128,down_dims=(512,1024,2048),kernel_size=5,n_groups=8,cond_predict_scale=True)
 else:
  # The official FlowPolicy core is used directly. Replace only its point-cloud encoder
  # and remove unused point-cloud bookkeeping in the task-local source copy.
  import flowpolicy_rgb as flow
  class FlowEncoder(MultiImageObsEncoder):
   def __init__(self,**kwargs):
    e=encoder();nn.Module.__init__(self);self.__dict__.update(e.__dict__)
   def output_shape(self):return 522
  flow.FlowPolicyEncoder=FlowEncoder
  from omegaconf import OmegaConf
  policy=flow.FlowPolicy(shape_meta=OmegaConf.create(META),horizon=4,n_action_steps=1,n_obs_steps=2,diffusion_step_embed_dim=128,down_dims=(512,1024,2048),encoder_output_dim=64,pointnet_type='mlp',pointcloud_encoder_cfg=OmegaConf.create(dict(in_channels=3,out_channels=64,use_layernorm=True,final_norm='layernorm',normal_channel=False)),Conditional_ConsistencyFM=dict(eps=.01,num_segments=2,boundary=1,delta=.01,alpha=1e-5,num_inference_step=1))
 return policy

def fit_normalizer(policy,data):
 # Native limits normalization of task-local OCT and motion; no absolute target/XYZ.
 octs=data['observation.oct'];valid=octs[...,3:4]>.5;safe=torch.cat([torch.where(valid,octs[...,:3],0),valid.float()],dim=-1)
 velocities=data['observation.velocity'][:,None,:].expand(-1,2,-1)
 prev=data['observation.previous_action'][:,None,:].expand(-1,2,-1)
 low=torch.cat([safe,velocities,prev],dim=-1)
 norm=LinearNormalizer();norm.fit(dict(lowdim=low,action=data['action']),last_n_dims=1,mode='limits')
 norm['rgb']=SingleFieldLinearNormalizer.create_identity()
 policy.set_normalizer(norm)
 return low

def batch(data,images,ids,horizon):
 octs=data['observation.oct'][ids];valid=octs[...,3:4]>.5;safe=torch.cat([torch.where(valid,octs[...,:3],0),valid.float()],dim=-1)
 # v3 provides current encoder interval speed and previous accepted instruction,
 # used as current context for the same two real sensor frames.
 velocity=data['observation.velocity'][ids,None,:].expand(-1,2,-1);previous=data['observation.previous_action'][ids,None,:].expand(-1,2,-1)
 return dict(obs=dict(rgb=images[ids].float()/255.,lowdim=torch.cat([safe,velocity,previous],-1)),action=data['action'][ids,:horizon])
class Inference:
 def __init__(self,method,checkpoint):
  cp=torch.load(checkpoint,map_location='cpu',weights_only=False);assert cp['method']==method
  self.policy=make(method);self.policy.load_state_dict(cp['ema'],strict=True);self.policy.to('cuda').eval();self.history=[]
 @torch.no_grad()
 def action(self,rgb,state,oct4,velocity,previous):
  self.history.append((image(rgb),np.asarray(oct4,dtype=np.float32).copy()));self.history=self.history[-2:]
  if len(self.history)<2:return np.zeros(3,dtype=np.float32)
  octs=np.stack([o for _,o in self.history]);valid=octs[:,3]>.5;octs[~valid,:3]=0
  low=np.concatenate([octs,np.broadcast_to(velocity,(2,3)),np.broadcast_to(previous,(2,3))],axis=-1)
  obs=dict(rgb=torch.stack([i for i,_ in self.history])[None].cuda(),lowdim=torch.as_tensor(low,dtype=torch.float32,device='cuda')[None])
  # Existing data labels are same-tick a_j..a_j+15, unlike native buffers with
  # an extra past-action slot. Choose current action_pred[0], never native slot1.
  result=self.policy.predict_action(obs)
  return result['action_pred'][0,0].float().cpu().numpy()
