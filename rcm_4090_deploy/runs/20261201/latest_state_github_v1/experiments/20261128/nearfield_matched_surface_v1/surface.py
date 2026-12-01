"""Offline eye-reference posterior ellipsoid proxy scoring only."""
from __future__ import annotations

import numpy as np


def ellipsoid_frame(scene):
    geom = scene.model.geom("eye_reference").id
    return (
        scene.data.geom_xpos[geom].astype(float).copy() * 1000.0,
        scene.data.geom_xmat[geom].reshape(3, 3).astype(float).copy(),
        scene.model.geom_size[geom].astype(float).copy() * 1000.0,
    )


def point_metrics(point_world_mm, center_mm, rotation, radii_mm):
    local = rotation.T @ (np.asarray(point_world_mm, dtype=float) - center_mm)
    unit = local / radii_mm
    norm = float(np.linalg.norm(unit))
    radius = float(np.linalg.norm(local))
    signed_radial_gap = float(radius * (norm - 1.0) / norm) if norm > 0 else -float(np.min(radii_mm))
    posterior = bool(unit[2] >= 0.9)
    outside = bool(norm > 1.0 + 1e-9)
    outside_posterior = bool(posterior and outside)
    inside_margin = float(np.min(radii_mm) * max(0.0, 1.0 - norm))
    return dict(
        world_xyz_mm=np.asarray(point_world_mm, dtype=float).tolist(),
        eye_local_mm=local.tolist(),
        normalized_xyz=unit.tolist(),
        ellipsoid_value=float(norm * norm),
        normalized_radius=norm,
        signed_radial_surface_offset_mm=signed_radial_gap,
        signed_radial_surface_offset_um=signed_radial_gap * 1000.0,
        inside_ellipsoid=bool(not outside),
        posterior_cap=posterior,
        outside_posterior_proxy=outside_posterior,
        inside_clearance_lower_bound_mm=inside_margin,
        outside_depth_mm=max(0.0, signed_radial_gap) if outside_posterior else 0.0,
    )


def score_episode(points_mm, center_mm, rotation, radii_mm, target_world_mm):
    rows = [point_metrics(point, center_mm, rotation, radii_mm) for point in np.asarray(points_mm)]
    target = point_metrics(target_world_mm, center_mm, rotation, radii_mm)
    outside = [row for row in rows if row["outside_posterior_proxy"]]
    inside = [row for row in rows if not row["outside_posterior_proxy"]]
    return dict(
        samples=len(rows),
        inside_ellipsoid_samples=sum(row["inside_ellipsoid"] for row in rows),
        outside_ellipsoid_samples=sum(not row["inside_ellipsoid"] for row in rows),
        outside_posterior_proxy_samples=len(outside),
        outside_posterior_proxy_max_depth_mm=max((row["outside_depth_mm"] for row in outside), default=0.0),
        outside_posterior_proxy_max_depth_um=max((row["outside_depth_mm"] * 1000.0 for row in outside), default=0.0),
        minimum_inside_clearance_lower_bound_mm=min(
            (row["inside_clearance_lower_bound_mm"] for row in inside),
            default=None,
        ),
        minimum_signed_radial_offset_mm=min(row["signed_radial_surface_offset_mm"] for row in rows),
        maximum_signed_radial_offset_mm=max(row["signed_radial_surface_offset_mm"] for row in rows),
        no_posterior_proxy_crossing=bool(not outside),
        target=target,
        first=rows[0] if rows else None,
        last=rows[-1] if rows else None,
        per_sample=rows,
        definition=dict(
            proxy="MuJoCo eye_reference ellipsoid",
            meaning="illustrative posterior fundus proxy, not measured retina",
            posterior_cap="normalized local z >= 0.9",
            crossing="normalized radius > 1 and normalized local z >= 0.9",
            signed_radial_offset="radial distance from center scaled by (norm-1)/norm; outside is positive",
            inside_clearance_lower_bound="min(radii) * (1 - normalized radius), a conservative lower bound",
        ),
    )

