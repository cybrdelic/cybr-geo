"""Small native-part records for explicit representation delivery.

These records bind completed native geometry to rigid placements and explicit
material roles. They are not an assembly checker, construction registry, or a
claim that arbitrary named geometry implements a functional component. Product
recipes, camera definitions and material palettes belong in examples or apps.
Native shape handles and display payloads must be treated as immutable.
"""
from dataclasses import dataclass, field
import math

import numpy as np

from .solid import Solid

__all__ = ['Part', 'Bundle', 'translation', 'rotation']


def translation(x=0., y=0., z=0.):
    """Return a finite rigid 4x4 translation in the model's consistent units."""
    xyz = np.asarray((x, y, z), dtype=float)
    if not np.isfinite(xyz).all():
        raise ValueError('Translation requires finite coordinates')
    matrix = np.eye(4)
    matrix[:3, 3] = xyz
    return matrix


def rotation(axis, degrees):
    """Return a proper 4x4 rotation about a finite nonzero origin-axis."""
    a = np.asarray(axis, dtype=float)
    if a.shape != (3,) or not np.isfinite(a).all() or not math.isfinite(degrees):
        raise ValueError('Rotation requires a finite three-dimensional axis and angle')
    norm = float(np.linalg.norm(a))
    if not math.isfinite(norm) or norm < 1e-12:
        raise ValueError('Rotation axis must be nonzero')
    a = a / norm
    x, y, z = a
    theta = math.radians(degrees)
    c, s = math.cos(theta), math.sin(theta)
    cross = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    matrix = np.eye(4)
    matrix[:3, :3] = c * np.eye(3) + (1-c) * np.outer(a, a) + s * cross
    return matrix


@dataclass(frozen=True)
class Part:
    """A completed native definition with an immutable proper rigid placement.

    ``material`` is an application-owned key, never inferred from ``name``.
    ``display`` may carry an explicitly qualified constructor-owned display
    payload; the native solid remains authoritative. NativeScene otherwise
    tessellates that same native solid.
    """
    name: str
    solid: Solid
    material: str
    matrix: object = None
    group: str = ''
    role: str = ''
    display: object = None

    def __post_init__(self):
        if not isinstance(self.solid, Solid):
            raise TypeError('Part requires a constructed CYBR Solid')
        if not isinstance(self.name, str) or not self.name:
            raise ValueError('Part needs a nonempty semantic identity')
        if not isinstance(self.material, str) or not self.material:
            raise ValueError('Part needs an explicit material key')
        matrix = np.eye(4) if self.matrix is None else np.asarray(self.matrix, dtype=float).copy()
        if matrix.shape != (4, 4) or not np.isfinite(matrix).all():
            raise ValueError('Placement must be a finite 4x4 matrix')
        if not np.allclose(matrix[3], (0, 0, 0, 1), atol=1e-12, rtol=0.):
            raise ValueError('Placement must be affine')
        linear = matrix[:3, :3]
        if (not np.allclose(linear.T @ linear, np.eye(3), atol=1e-9, rtol=0.)
                or not math.isclose(float(np.linalg.det(linear)), 1., abs_tol=1e-9, rel_tol=0.)):
            raise ValueError('Placement must preserve shape and handedness')
        matrix.flags.writeable = False
        object.__setattr__(self, 'matrix', matrix)


@dataclass(frozen=True)
class Bundle:
    """A feature's named native parts and optional descriptive observations.

    The tuple and contained native handles are immutable-operation outputs.
    ``metrics`` is descriptive data; it does not grant mechanical validity or
    replace a constructor's functional obligations.
    """
    parts: tuple[Part, ...]
    metrics: dict = field(default_factory=dict)
