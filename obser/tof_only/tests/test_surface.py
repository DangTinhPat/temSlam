import unittest

import numpy as np

from obser.tof_only.surface import triangulate


class SurfaceTests(unittest.TestCase):
    def test_fills_sampled_patch_without_crossing_gap(self):
        u, v = np.meshgrid(np.arange(7)*.05, np.arange(6)*.05)
        patch = np.column_stack((u.ravel(), np.zeros(u.size), v.ravel()))
        points = np.vstack((patch, patch + [.8, 0., 0.]))
        vertices, triangles = triangulate(points, .14)
        self.assertGreater(len(triangles), 70)
        x = vertices[triangles, 0]
        self.assertTrue(np.all((x < .5).all(axis=1) | (x > .5).all(axis=1)))

    def test_line_has_no_surface(self):
        points = np.column_stack((np.arange(12)*.04, np.zeros((12, 2))))
        _, triangles = triangulate(points, .15)
        self.assertEqual(len(triangles), 0)

class PatchSurfaceTests(unittest.TestCase):
    def test_sparse_rows_are_linked_but_observed_opening_is_preserved(self):
        from obser.tof_only.surface import patch_mesh
        u, v = np.meshgrid(np.arange(0., .73, .04), np.arange(.10, .61, .12))
        points = np.column_stack((u.ravel(), np.zeros(u.size), v.ravel()))
        points = points[(points[:, 0] <= .24) | (points[:, 0] >= .44)]
        origins = np.array([[.34, -.6, .28], [.34, -.7, .29], [.34, -.8, .30]])
        hits = origins.copy()
        hits[:, 1] = .5
        xyz, faces = patch_mesh(points, .24, (origins, hits, np.arange(3)))
        self.assertGreater(len(faces), 40)

        def crosses_gap(triangles):
            x, z = triangles[:, :, 0], triangles[:, :, 2]
            return np.any((x.min(axis=1) < .34) & (x.max(axis=1) > .34)
                          & (z.min(axis=1) <= .29) & (z.max(axis=1) >= .29))

        self.assertFalse(crosses_gap(xyz[faces]))
        same_frame, links = patch_mesh(points, .24, (origins, hits, np.zeros(3, dtype=int)))
        self.assertTrue(crosses_gap(same_frame[links]))
        self.assertLess(np.max(abs(xyz[:, 1])), 1e-8)

    def test_wall_fit_joins_height_rows_without_consuming_a_seat_surface(self):
        from obser.tof_only.surface import fit_wall
        along, height = np.meshgrid(np.arange(0., 2.4, .06), [.12, .25, .38, .51])
        wall = np.column_stack((along.ravel(), .014*np.sin(height.ravel()*12), height.ravel()))
        x, y = np.meshgrid(np.arange(.38, .95, .05), np.arange(.24, .62, .05))
        seat = np.column_stack((x.ravel(), y.ravel(), np.full(x.size, .33)))
        points = np.vstack((wall, seat))
        normals = np.array([[0., 1., 0.], [0., 0., 1.]])
        band, _, axes = fit_wall(points, points[[0, len(wall)]], normals)
        np.testing.assert_array_equal(band, np.arange(len(points)) < len(wall))
        self.assertEqual(axes[2, 0], 0.)
        np.testing.assert_equal(axes[:, 2], [0., 0., 1.])

    def test_seat_and_short_upright_face_use_distinct_patches(self):
        from obser.tof_only.surface import patch_mesh
        u, z = np.meshgrid(np.arange(0., .97, .04), [.12, .24, .36, .48])
        side = np.column_stack((u.ravel(), .012*np.sin(z.ravel()*15), z.ravel()))
        x, y = np.meshgrid(np.arange(.18, .81, .04), np.arange(.10, .46, .04))
        seat = np.column_stack((x.ravel(), y.ravel(), np.full(x.size, .34)))
        empty = np.empty((0, 3))
        vertices, faces = patch_mesh(np.vstack((side, seat)), .18, (empty, empty, np.empty(0, dtype=int)))
        triangles = vertices[faces]
        centers = triangles.mean(axis=1)
        front = triangles[abs(centers[:, 1]) < .045]
        top = triangles[(centers[:, 1] >= .14) & (centers[:, 1] <= .43)]
        self.assertGreater(len(front), 60)
        self.assertGreater(len(top), 60)
        self.assertTrue((np.ptp(front[:, :, 2], axis=1) > .08).all())
        np.testing.assert_allclose(top[:, :, 2], .34, atol=.01)

    def test_surface_support_requires_returns_inside_the_face(self):
        from obser.tof_only.surface import observed_faces
        triangle = np.array([[0., 0., 0.], [.16, 0., 0.], [0., .16, 0.]])
        triangles = np.stack((triangle, triangle + [1., 0., 0.], triangle + [2., 0., 0.]))
        positions = np.array([[1/3, 1/3, 1/3], [.6, .2, .2], [.2, .6, .2], [.2, .2, .6]]) @ triangle
        hits = np.vstack((triangle, positions + [1., 0., .01], positions + [2., 0., .04]))
        np.testing.assert_array_equal(observed_faces(triangles, hits, np.arange(len(hits))),
                                      [False, True, False])
        np.testing.assert_array_equal(observed_faces(triangles, hits, np.zeros(len(hits), dtype=int)),
                                      [False, False, False])

    def test_observation_winding_follows_sensor_side_for_both_surfaces(self):
        from obser.tof_only.surface import face_observations
        first = np.array([[0., 0., 0.], [.16, 0., 0.], [0., .16, 0.]])
        triangles = np.stack((first, first + [1., 0., 0.]))
        probes = np.array([[1/3, 1/3, 1/3], [.6, .2, .2], [.2, .6, .2], [.2, .2, .6]]) @ triangles
        hits = probes.reshape(-1, 3)
        origins = hits + np.repeat([[0., 0., -.5], [0., 0., .5]], 4, axis=0)
        observed, facing = face_observations(triangles, hits, np.arange(len(hits)), origins)
        np.testing.assert_array_equal(observed, [True, True])
        self.assertLess(facing[0], -.9)
        self.assertGreater(facing[1], .9)

    def test_surface_smoothing_moves_noise_keeps_hole_boundary_and_face_indices(self):
        from obser.tof_only.surface import smooth_surface
        import trimesh

        x, y = np.meshgrid(np.arange(7)*.05, np.arange(7)*.05)
        z = np.zeros_like(x)
        z[3, 3] = .012
        vertices = np.column_stack((x.ravel(), y.ravel(), z.ravel()))
        index = np.arange(49).reshape(7, 7)
        a, b, c, d = [part.ravel() for part in (index[:-1,:-1], index[:-1,1:], index[1:,:-1], index[1:,1:])]
        faces = np.vstack((np.column_stack((a,b,c)), np.column_stack((b,d,c))))
        mesh = trimesh.Trimesh(vertices=vertices, faces=faces, process=False)
        smooth_surface(mesh)
        border = np.unique(mesh.edges_sorted[np.bincount(mesh.edges_unique_inverse)[mesh.edges_unique_inverse] == 1])
        np.testing.assert_array_equal(mesh.vertices[border], vertices[border])
        np.testing.assert_array_equal(mesh.faces, faces)
        self.assertLess(mesh.vertices[24, 2], vertices[24, 2])
        self.assertLessEqual(np.linalg.norm(mesh.vertices-vertices,axis=1).max(), .012001)

    def test_fill_weight_expands_planar_links_and_respects_free_space(self):
        from obser.tof_only.surface import patch_mesh
        x, z = np.meshgrid(np.r_[np.arange(0., .241, .04), np.arange(.44, .721, .04)],
                           np.arange(.10, .61, .06))
        cloud = np.column_stack((x.ravel(), np.zeros(x.size), z.ravel()))
        empty = (np.empty((0, 3)), np.empty((0, 3)), np.empty(0, dtype=int))
        base, faces = patch_mesh(cloud, .18, empty)
        stronger, extra = patch_mesh(cloud, .18, empty, fill=1.5)
        self.assertGreater(len(extra), len(faces))
        hits = np.array([[.34, .6, .28], [.34, .6, .29], [.34, .6, .30]])
        seen, allowed = patch_mesh(cloud, .18, (hits - [0., 1.2, 0.], hits, np.arange(3)), fill=1.5)

        def spans_opening(triangles):
            x, z = triangles[:, :, 0], triangles[:, :, 2]
            return ((x.min(axis=1) < .34) & (x.max(axis=1) > .34)
                    & (z.min(axis=1) <= .29) & (z.max(axis=1) >= .29)).any()

        self.assertFalse(spans_opening(base[faces]))
        self.assertTrue(spans_opening(stronger[extra]))
        self.assertFalse(spans_opening(seen[allowed]))
