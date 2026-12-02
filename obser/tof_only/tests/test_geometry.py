import json
from pathlib import Path

import numpy as np
import pytest

from obser.tof_only.geometry import DEFAULT_SCENE, session_geometry, tof_geometry


def test_session_geometry_prefers_calibration_then_recorded_scene(tmp_path):
    assert session_geometry(tmp_path) == DEFAULT_SCENE
    recorded = tmp_path/'recorded.xml'
    (tmp_path/'scan_route.json').write_text(json.dumps({'scene': str(recorded)}))
    assert session_geometry(tmp_path) == recorded

    calibration = tmp_path/'tof_geometry.xml'
    calibration.touch()
    assert session_geometry(tmp_path) == calibration

    override = Path('custom.xml')
    assert session_geometry(tmp_path, override) == override


def test_calibration_projects_64_forward_rays_and_rejects_parallel_axes(tmp_path):
    xml = tmp_path/'tof_geometry.xml'
    xml.write_text('<mujoco><camera name="tof_camera" pos=".1 0 .2" '
                   'xyaxes="0 -1 0 0 0 1" fovy="45"/></mujoco>')
    mount, rays = tof_geometry(xml)
    np.testing.assert_allclose(mount, [.1, 0., .2])
    assert rays.shape == (64, 3) and np.all(rays[:, 0] > 0.)
    np.testing.assert_allclose(np.linalg.norm(rays, axis=1), 1.)
    xml.write_text(xml.read_text().replace('0 -1 0 0 0 1', '0 -1 0 0 1 0'))
    with pytest.raises(ValueError, match='orthonormal'):
        tof_geometry(xml)
