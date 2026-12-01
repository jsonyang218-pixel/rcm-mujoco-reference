"""Candidate: remove redundant finite-difference velocity conditioning.

Current/previous measured OCT and previous accepted action remain available.
This is a trained input ablation inside the learned policy, never an action
filter, stopping rule, geometric controller or use of evaluation truth.
"""
import types
import torch

def install(model):
    if getattr(model, '_xz_no_velocity', False):
        return model
    model._xz_original_condition = model._condition
    def condition(self, image, state, oct_feature, velocity, previous_action):
        return self._xz_original_condition(image, state, oct_feature,
                                          torch.zeros_like(velocity), previous_action)
    model._condition = types.MethodType(condition, model)
    model._xz_no_velocity = True
    return model
