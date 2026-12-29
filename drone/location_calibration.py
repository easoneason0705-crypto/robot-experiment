"""Rigid transform from grid coordinates to flight-controller coordinates, in cm."""

import json
from dataclasses import dataclass
from pathlib import Path

import numpy as np


def _points(values, shape):
    points = np.asarray(values, dtype=float)
    if points.shape != shape or not np.isfinite(points).all():
        raise ValueError(f'expected finite coordinates with shape {shape}')
    return points


@dataclass(frozen=True)
class LocationCalibration:
    rotation: np.ndarray
    translation: np.ndarray
    rms_error_cm: float
    max_error_cm: float

    def __post_init__(self):
        rotation = _points(self.rotation, (3, 3)).copy()
        translation = _points(self.translation, (3,)).copy()
        if not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-6, rtol=0):
            raise ValueError('calibration rotation is not orthogonal')
        if not np.isclose(np.linalg.det(rotation), 1.0, atol=1e-6, rtol=0):
            raise ValueError('calibration rotation must be right-handed')
        if not np.isfinite(self.max_error_cm) or not 0 <= self.rms_error_cm <= self.max_error_cm:
            raise ValueError('invalid calibration residual')
        rotation.setflags(write=False)
        translation.setflags(write=False)
        object.__setattr__(self, 'rotation', rotation)
        object.__setattr__(self, 'translation', translation)

    @classmethod
    def fit(cls, local_points, global_points, max_residual_cm=3.0):
        if not np.isfinite(max_residual_cm) or max_residual_cm <= 0:
            raise ValueError('maximum residual must be positive')
        local = _points(local_points, (3, 3))
        global_ = _points(global_points, (3, 3))
        if np.any(global_ < -32768) or np.any(global_ > 32767):
            raise ValueError('global reference coordinates exceed signed int16 range')
        local_center = local.mean(axis=0)
        global_center = global_.mean(axis=0)
        source = local - local_center
        target = global_ - global_center
        for points in (source, target):
            singular = np.linalg.svd(points, compute_uv=False)
            if singular[1] < max(1.0, 0.02 * singular[0]):
                raise ValueError('each set needs three well-separated, non-collinear points')
        left, _, right = np.linalg.svd(source.T @ target)
        handedness = np.eye(3)
        handedness[2, 2] = np.linalg.det(right.T @ left.T)
        rotation = right.T @ handedness @ left.T
        translation = global_center - rotation @ local_center
        errors = np.linalg.norm(local @ rotation.T + translation - global_, axis=1)
        rms = float(np.sqrt(np.mean(errors**2)))
        maximum = float(errors.max())
        if maximum > max_residual_cm:
            raise ValueError(f'calibration max residual {maximum:.2f} cm exceeds {max_residual_cm:g} cm')
        return cls(rotation, translation, rms, maximum)

    @property
    def orthogonality_error(self):
        return float(np.linalg.norm(self.rotation.T @ self.rotation - np.eye(3)))

    def to_global(self, local):
        return self.rotation @ _points(local, (3,)) + self.translation

    def to_local(self, global_):
        return self.rotation.T @ (_points(global_, (3,)) - self.translation)

    def save(self, path):
        data = {
            'version': 1, 'units': 'cm',
            'rotation': self.rotation.tolist(), 'translation': self.translation.tolist(),
            'rms_error_cm': self.rms_error_cm, 'max_error_cm': self.max_error_cm,
            'orthogonality_error': self.orthogonality_error,
        }
        Path(path).write_text(json.dumps(data, indent=2, allow_nan=False) + '\n', encoding='utf-8')

    @classmethod
    def load(cls, path):
        data = json.loads(Path(path).read_text(encoding='utf-8'))
        if not isinstance(data, dict) or data.get('version') != 1 or data.get('units') != 'cm':
            raise ValueError('expected version 1 calibration in cm')
        try:
            return cls(data['rotation'], data['translation'],
                       float(data['rms_error_cm']), float(data['max_error_cm']))
        except (KeyError, TypeError) as error:
            raise ValueError('invalid calibration file') from error
