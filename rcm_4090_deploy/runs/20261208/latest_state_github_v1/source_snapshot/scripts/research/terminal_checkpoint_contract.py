"""Checkpoint identity rules; fixed-final never selects an alternative."""
from scripts.research.terminal_steady_coverage import STEADY_RECIPE, registration
from scripts.research.terminal_oct_contract import OCT20_RECIPE, validate_normalization
from scripts.research.terminal_oct10_contract import OCT10_RECIPE, validate_normalization as validate_normalization10
LEGACY_RECIPE = 'terminal-joint-replay/v1'
FIXED_RECIPE = 'terminal-consistent-fixed-final/v1'
FIXED_SELECTION = dict(mode='fixed-final', step=1200, diagnostic_steps=[600, 900],
                       fallback=False, early_stop=False)

def validate_selection(plan):
    registration(plan)
    if plan.get('recipe') == OCT10_RECIPE:
        validate_normalization10(plan)
    else:
        validate_normalization(plan)
    recipe = plan.get('recipe')
    if recipe == LEGACY_RECIPE:
        if 'selection' in plan:
            raise ValueError('legacy recipe does not accept selection overrides')
    elif recipe in {FIXED_RECIPE, STEADY_RECIPE, OCT20_RECIPE, OCT10_RECIPE}:
        if plan.get('selection') != FIXED_SELECTION:
            raise ValueError('fixed-final recipe requires exact predeclared1200 contract')
    else:
        raise ValueError('unknown recipe')

def admitted_checkpoint(candidates, recipe):
    if recipe in {FIXED_RECIPE, STEADY_RECIPE, OCT20_RECIPE, OCT10_RECIPE}:
        final = [c for c in candidates if c['step'] == 1200]
        if len(final) != 1:
            raise ValueError('exactly one fixed1200 checkpoint required')
        candidate = final[0]
        return candidate if candidate['legacy_passed'] and candidate['new_passed'] else None
    if recipe == LEGACY_RECIPE:
        eligible = [c for c in candidates if c['legacy_passed'] and c['new_passed']]
        return min(eligible, key=lambda c:c['selection_mse']) if eligible else None
    raise ValueError('unknown recipe')
