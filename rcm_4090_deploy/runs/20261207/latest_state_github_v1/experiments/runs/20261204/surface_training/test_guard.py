"""Critical new admission paths and old-semantics/mismatched20um rejection."""
import copy,json,sys
from pathlib import Path
from evidence import OUT,save,log
from surface_admission import enforce
from lerobot_training.label_integrity import LabelIntegrityError


def main():
    plan=json.loads((OUT/'training_plan.json').read_text())
    bundles,receipt=enforce(plan)
    assert receipt['status']=='admitted' and 'torch' not in sys.modules
    passed=1
    log('surface_guard_valid_plan',dict(status='passed',model_imported=False,rows=receipt['rows']))
    for name,change in [('old-recipe',{'recipe':'terminal-consistent-steady-oct20-fixed-final/v1'}),
                        ('old-OCT50',{'input_contract':dict(plan['input_contract'],oct='divide50')}),
                        ('old-teacher',{'surface_contract':dict(plan['surface_contract'],teacher='legacy-platform4')}),
                        ('old-replay-loss',{'loss':dict(plan['loss'],old_auxiliary_sources=['legacy_ab'])}),
                        ('wrong-checkpoint',{'initial_sha256':'a'*64}),
                        ('unknown-fields',{'mystery_labels':'old'})]:
        rejected=False
        try:enforce(dict(plan,**change))
        except LabelIntegrityError:rejected=True
        assert rejected and 'torch' not in sys.modules,name
        passed+=1;log('surface_guard_reject_'+name,dict(status='passed',rejected=True,model_imported=False))
    save('guard_tests.json',dict(status='passed',checks=passed,model_imported=False,optimizer_steps=0))


if __name__=='__main__':
    try:main()
    except BaseException as e:log('surface_guard_tests_failed',dict(status='failed',error=repr(e)));raise
