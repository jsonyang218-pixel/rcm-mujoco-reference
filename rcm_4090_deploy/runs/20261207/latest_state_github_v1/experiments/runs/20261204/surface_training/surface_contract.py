"""Separate surface-target semantics; old labels never acquire these IDs by inference."""
import math
from surface_execution import EXECUTION_ID

CONTRACT = dict(
    schema='surface-target-contract/v2', teacher='surface-lattice-preview/v2',
    execution=EXECUTION_ID, target='original-world-surface-point/v1',
    target_offset_um=0., target_surface_representation_tolerance_um=.05,
    maximum_penetration_um=2., oct_scale_um=20.,
    world_error_limit_um=12.5, approach_speed_gate='deferred',
    stop_rule='unchanged-best-local-target-and-encoder-settled/v1',
)


def validate_contract(value):
    if not isinstance(value, dict) or value != CONTRACT:
        raise ValueError('Surface contract differs; old/unknown teacher or execution labels rejected')
    # bool==number in Python must not admit mislabeled numeric configuration.
    for name in ('target_offset_um', 'target_surface_representation_tolerance_um', 'maximum_penetration_um', 'oct_scale_um', 'world_error_limit_um'):
        if type(value[name]) not in (int, float) or not math.isfinite(value[name]):
            raise ValueError('Invalid numeric contract field: ' + name)
    return dict(value)


def admit_label(metadata, expected_sources, implementation_sha256):
    """Metadata check only; does not admit files into the guarded training entry."""
    validate_contract(metadata.get('contract'))
    if metadata.get('raw_source_sha256') not in expected_sources:
        raise ValueError('Unregistered raw source')
    if (metadata.get('label_generator_sha256') != implementation_sha256
            or not implementation_sha256 or len(implementation_sha256) != 64):
        raise ValueError('Unpinned label generator')
    if metadata.get('label_status') != 'recomputed-and-preview-verified':
        raise ValueError('Historical labels cannot be renamed into the surface task')
    return True
