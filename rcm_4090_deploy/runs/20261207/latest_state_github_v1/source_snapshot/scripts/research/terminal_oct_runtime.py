"""OCT20 inference entry: no implicit conversion or50um checkpoint fallback."""
def load(checkpoint,plan):
    from lerobot_training import label_integrity as guard
    from scripts.research.terminal_oct_contract import validate_checkpoint,install20,assert_model20
    import gc
    import sys
    import torch
    bundles,receipt=guard.enforce(plan)
    assert receipt['status']=='admitted'
    del bundles;gc.collect()
    cp=torch.load(checkpoint,map_location='cpu',weights_only=False,mmap=True)
    validate_checkpoint(cp,plan)
    sys.path.insert(0,str(guard.ROOT/'runs/20261201/policy_terminal_braking_v5/implementation'))
    import common_v5 as original
    evaluator=original.policy(checkpoint)
    # The historical installer restores50um; explicitly restore and verify the
    # checkpoint's20um contract before exposing any action call.
    install20(evaluator.model,plan)
    for key,tensor in evaluator.model.state_dict().items():
        if not torch.equal(tensor.detach().cpu(),cp['model'][key]):
            raise ValueError('Inference checkpoint tensor mismatch: '+key)
    action=evaluator.get_action
    def checked_action(*args,**kwargs):
        assert_model20(evaluator.model)
        return action(*args,**kwargs)
    evaluator.get_action=checked_action
    evaluator.oct20_identity=cp['normalization_contract']
    del cp;gc.collect()
    return evaluator
