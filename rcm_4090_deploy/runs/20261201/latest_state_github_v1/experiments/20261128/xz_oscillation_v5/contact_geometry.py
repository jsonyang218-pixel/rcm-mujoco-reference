"""Offline geometric evaluation of a point tip and an ellipsoid proxy.
This is not a physical retina, a contact-force model, or a controller input.
"""
import numpy as np
from scipy.optimize import brentq

def signed_tip_gap(point, center, rotation, radii):
    point=np.asarray(point,dtype=float); center=np.asarray(center,dtype=float); R=np.asarray(rotation,dtype=float); radii=np.asarray(radii,dtype=float)
    if point.shape!=(3,) or center.shape!=(3,) or R.shape!=(3,3) or radii.shape!=(3,) or not np.isfinite(point).all() or not np.isfinite(center).all() or not np.isfinite(R).all() or not np.isfinite(radii).all() or np.any(radii<=0): raise ValueError('invalid geometry')
    if not np.allclose(R.T@R,np.eye(3),atol=1e-8): raise ValueError('rotation must be orthonormal')
    local=(point-center)@R; a2=radii*radii; level=np.sum(local*local/a2)
    if abs(level-1)<1e-14: return 0.0
    # The monotone normal-projection branch is unique in this near-surface band.
    # Reject central/deep points where another branch or pole could be nearest.
    if level<0.81: raise ValueError('outside validated near-surface band')
    def f(t): return np.sum(a2*local*local/(a2+t)**2)-1
    if level>1:
        hi=max(a2.max(),np.linalg.norm(local)*radii.max())
        while f(hi)>0: hi*=2
        lam=brentq(f,0,hi,xtol=1e-14)
    else:
        lo=-a2.min()+1e-10
        if f(lo)<=0: raise ValueError('projection branch ambiguous')
        lam=brentq(f,lo,0,xtol=1e-14)
    nearest=a2*local/(a2+lam); gap=np.linalg.norm(nearest-local)
    return float(gap if level<1 else -gap)
