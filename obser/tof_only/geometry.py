"""Resolve and load geometry for a fixed ToF sensor."""
import json
from pathlib import Path
from xml.etree import ElementTree

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
DEFAULT_SCENE = ROOT/'simulation/scenarios/bmap1_demo_fixed_camera.xml'


def session_geometry(session, override=None):
    if override is not None:
        return override
    calibration = session/'tof_geometry.xml'
    if calibration.is_file():
        return calibration
    route = session/'scan_route.json'
    if route.is_file():
        return ROOT/json.loads(route.read_text())['scene']
    return DEFAULT_SCENE


def tof_geometry(scene):
    camera = ElementTree.parse(scene).find(".//camera[@name='tof_camera']")
    if camera is None:
        raise ValueError('Scene is missing the fixed ToF mount')
    mount = np.array(camera.get('pos', '').split(), dtype=float)
    axes = np.array(camera.get('xyaxes', '').split(), dtype=float)
    fovy = float(camera.get('fovy', 'nan'))
    if (mount.shape != (3,) or axes.shape != (6,) or not np.isfinite(mount).all()
            or not np.isfinite(axes).all() or not 0 < fovy < 180):
        raise ValueError('Invalid ToF calibration: expected pos, xyaxes and fovy')
    right, up = axes.reshape(2, 3)
    if (not np.allclose(np.linalg.norm(axes.reshape(2, 3), axis=1), 1., atol=.01)
            or abs(right @ up) > .01):
        raise ValueError('ToF calibration axes must be orthonormal')
    scale = np.tan(np.deg2rad(fovy / 2))
    grid = (np.arange(8) * 2 + 1) / 8 - 1
    rays = -np.cross(right, up) + scale * (grid[None, :, None] * right - grid[:, None, None] * up)
    rays = rays.reshape(64, 3)
    rays /= np.linalg.norm(rays, axis=1, keepdims=True)
    return mount, rays
