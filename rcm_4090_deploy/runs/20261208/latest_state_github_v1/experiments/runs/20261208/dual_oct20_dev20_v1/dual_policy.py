"""One-way observed-OCT routing, preserving the two-frame action history."""
import numpy as np


class DualPolicy:
    def __init__(self, far, near, threshold_mm):
        self.far, self.near = far, near
        self.threshold_mm = float(threshold_mm)
        assert self.threshold_mm == .1
        self.device = near.device
        self.rgbd_render_quality = dict(offsamples=0, numslices=112, numstacks=64)
        self.reset_buffer()

    def reset_buffer(self, seed=None):
        self.far.reset_buffer(seed=seed)
        self.near.reset_buffer(seed=seed)
        self.active = False
        self.route = 'far'
        self.switch_receipt = None
        self.route_counts = dict(far=0, near=0)

    def warm_far(self, rgb, state, octv):
        assert not self.active and not self.far.obs_buffer
        raw = self.far.get_action(rgb, state, octv)
        assert np.all(raw == 0), 'One genuine startup observation must produce zero'

    def get_action(self, rgb, state, octv):
        distance_mm = float(np.linalg.norm(octv[:3])) if octv[3] > .5 else float('inf')
        if not self.active and distance_mm <= self.threshold_mm:
            assert not self.far.action_queue, 'Historical exec1 policy has no pending chunk'
            self.near.obs_buffer = list(self.far.obs_buffer)
            self.near.previous_action = self.far.previous_action.copy()
            self.near.regression_previous_action = self.far.regression_previous_action.copy()
            self.switch_receipt = dict(action_cycle=sum(self.route_counts.values()) + 1,
                                       observed_OCT_norm_mm=distance_mm,
                                       history_before=len(self.near.obs_buffer),
                                       previous_action=self.near.previous_action.tolist(),
                                       history_reset=False, physical_state_reset=False)
            self.active = True
        self.route = 'near' if self.active else 'far'
        self.route_counts[self.route] += 1
        policy = self.near if self.active else self.far
        return policy.get_action(rgb, state, octv)

    def record_applied_action(self, action):
        self.far.record_applied_action(action)
        self.near.record_applied_action(action)
