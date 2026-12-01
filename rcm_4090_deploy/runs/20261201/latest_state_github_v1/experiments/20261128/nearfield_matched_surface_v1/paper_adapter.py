"""Official paper policy adapters retained from paper_baselines_v1."""
from __future__ import annotations

import sys
from pathlib import Path

from common import OUT, PAPER

sys.path[:0] = [
    str(PAPER / "deps"),
    str(PAPER / "upstream/diffusion_policy-5ba07ac6661db573af695b419a7947ecb704690f"),
    str(PAPER / "upstream/FlowPolicy-86d10c14972b4eab083abec9026749c340f8e5ed/FlowPolicy"),
]

import numpy as np
import torch
from diffusers.schedulers.scheduling_ddpm import DDPMScheduler
from diffusion_policy.model.common.normalizer import LinearNormalizer, SingleFieldLinearNormalizer
from diffusion_policy.model.vision.multi_image_obs_encoder import MultiImageObsEncoder
from diffusion_policy.policy.diffusion_unet_image_policy import DiffusionUnetImagePolicy
from PIL import Image
from torch import nn
from torchvision import models

META = dict(
    action=dict(shape=[3]),
    obs=dict(
        rgb=dict(shape=[3, 84, 84], type="rgb"),
        lowdim=dict(shape=[10], type="low_dim"),
    ),
)


def image(rgb):
    resized = Image.fromarray(np.asarray(rgb, dtype=np.uint8)).resize((84, 84), Image.Resampling.BILINEAR)
    return torch.from_numpy(np.asarray(resized).copy()).permute(2, 0, 1).float() / 255.0


def encoder():
    resnet = models.resnet18(weights=None)
    resnet.fc = nn.Identity()
    return MultiImageObsEncoder(
        shape_meta=META,
        rgb_model=resnet,
        crop_shape=(76, 76),
        random_crop=True,
        use_group_norm=True,
        imagenet_norm=True,
    )


def make(method):
    if method == "diffusion_policy":
        return DiffusionUnetImagePolicy(
            shape_meta=META,
            noise_scheduler=DDPMScheduler(
                num_train_timesteps=100,
                beta_start=0.0001,
                beta_end=0.02,
                beta_schedule="squaredcos_cap_v2",
                variance_type="fixed_small",
                clip_sample=True,
                prediction_type="epsilon",
            ),
            obs_encoder=encoder(),
            horizon=16,
            n_action_steps=1,
            n_obs_steps=2,
            num_inference_steps=100,
            diffusion_step_embed_dim=128,
            down_dims=(512, 1024, 2048),
            kernel_size=5,
            n_groups=8,
            cond_predict_scale=True,
        )
    assert method == "flow_policy"
    flow_path = PAPER / "flowpolicy_rgb.py"
    sys.path.insert(0, str(PAPER))
    import flowpolicy_rgb as flow
    sys.path.pop(0)

    class FlowEncoder(MultiImageObsEncoder):
        def __init__(self, **kwargs):
            del kwargs
            source = encoder()
            nn.Module.__init__(self)
            self.__dict__.update(source.__dict__)

        def output_shape(self):
            return 522

    flow.FlowPolicyEncoder = FlowEncoder
    from omegaconf import OmegaConf

    return flow.FlowPolicy(
        shape_meta=OmegaConf.create(META),
        horizon=4,
        n_action_steps=1,
        n_obs_steps=2,
        diffusion_step_embed_dim=128,
        down_dims=(512, 1024, 2048),
        encoder_output_dim=64,
        pointnet_type="mlp",
        pointcloud_encoder_cfg=OmegaConf.create(
            dict(
                in_channels=3,
                out_channels=64,
                use_layernorm=True,
                final_norm="layernorm",
                normal_channel=False,
            )
        ),
        Conditional_ConsistencyFM=dict(
            eps=0.01,
            num_segments=2,
            boundary=1,
            delta=0.01,
            alpha=1e-5,
            num_inference_step=1,
        ),
    )


class Inference:
    """Task observation interface retained from the official-core adapter."""

    def __init__(self, method, checkpoint):
        checkpoint_data = torch.load(checkpoint, map_location="cpu", weights_only=False)
        assert checkpoint_data["method"] == method
        self.policy = make(method)
        self.policy.load_state_dict(checkpoint_data["ema"], strict=True)
        self.policy.to("cuda").eval()
        self.history = []

    def prime(self, rgb, oct4):
        self.history = [(image(rgb), np.asarray(oct4, dtype=np.float32).copy())]

    @torch.no_grad()
    def action(self, rgb, state, oct4, velocity, previous):
        self.history.append((image(rgb), np.asarray(oct4, dtype=np.float32).copy()))
        self.history = self.history[-2:]
        assert len(self.history) == 2
        octs = np.stack([entry[1] for entry in self.history])
        valid = octs[:, 3] > 0.5
        octs[~valid, :3] = 0
        low = np.concatenate(
            [
                octs,
                np.broadcast_to(velocity, (2, 3)),
                np.broadcast_to(previous, (2, 3)),
            ],
            axis=-1,
        )
        obs = dict(
            rgb=torch.stack([entry[0] for entry in self.history])[None].cuda(),
            lowdim=torch.as_tensor(low, dtype=torch.float32, device="cuda")[None],
        )
        result = self.policy.predict_action(obs)
        return result["action_pred"][0, 0].float().cpu().numpy()

