"""Triangulate locally supported surfaces in a ToF point cloud."""
import argparse
from collections import Counter
from pathlib import Path

import numpy as np
from scipy.spatial import Delaunay, QhullError, cKDTree


def cell_centroids(points, voxel):
    cells = np.floor(points / voxel).astype(int)
    _, labels = np.unique(cells, axis=0, return_inverse=True)
    sizes = np.bincount(labels)
    return np.column_stack([np.bincount(labels, weights=axis) / sizes for axis in points.T])


def triangulate(points, max_edge, voxel=.035):
    vertices = cell_centroids(points, voxel)
    if len(vertices) < 6:
        return vertices, np.empty((0, 3), dtype=int)

    tree = cKDTree(vertices)
    _, neighbours = tree.query(vertices, k=min(16, len(vertices)))
    patches = vertices[neighbours]
    centered = patches - patches.mean(axis=1, keepdims=True)
    values, bases = np.linalg.eigh(centered.transpose(0, 2, 1) @ centered)
    # Two independent directions are required to infer a local surface.
    planar = (values[:, 1] > .07 * values[:, 2]) & (values[:, 0] < .24 * values[:, 1])
    radius = max_edge * 1.15
    batches = tree.query_ball_point(vertices, radius)
    votes = Counter()
    for i in np.flatnonzero(planar):
        local = np.asarray(batches[i])
        offset = vertices[local] - vertices[i]
        normal = bases[i, :, 0]
        use = ((abs(offset @ normal) <= voxel * .68)
               & (abs(bases[local, :, 0] @ normal) >= .84) & planar[local])
        local, offset = local[use], offset[use]
        if len(local) < 5:
            continue
        try:
            simplices = local[Delaunay(offset @ bases[i, :, 1:]).simplices]
        except QhullError:
            continue
        for triangle in simplices[np.any(simplices == i, axis=1)]:
            votes[tuple(sorted(triangle))] += 1

    accepted = []
    edges_used = Counter()
    for face, count in sorted(votes.items(), key=lambda pair: (-pair[1], pair[0])):
        if count < 2:
            continue
        a, b, c = vertices[list(face)]
        edges = ((face[0], face[1]), (face[0], face[2]), (face[1], face[2]))
        if any(edges_used[e] >= 2 for e in edges):
            continue
        lengths = [np.linalg.norm(delta) for delta in (b-a, c-b, a-c)]
        area2 = np.linalg.norm(np.cross(b-a, c-a))
        # Reject long bridges and thin triangles spanning unsupported regions.
        if max(lengths) > max_edge or area2 < .13 * max(lengths)**2:
            continue
        accepted.append(face)
        edges_used.update(edges)
    return vertices, np.asarray(accepted, dtype=int).reshape(-1, 3)


def free_space_mask(plane, axes, xy, faces, evidence, max_edge):
    origins, hits, frames = evidence
    a = (origins - plane) @ axes[:, 0]
    b = (hits - plane) @ axes[:, 0]
    crossed = (a*b < 0) & (abs(b) > .14)
    fraction = a[crossed] / (a[crossed] - b[crossed])
    samples = (origins[crossed] + fraction[:, None]*(hits[crossed] - origins[crossed]) - plane) @ axes[:, 1:]
    # A ray close to an actual return is ambiguous at the current pose precision.
    clear = cKDTree(xy).query(samples)[0] > .052
    distinct_frames = frames[crossed][clear]
    tree = cKDTree(samples[clear])
    nearby = tree.query_ball_point(xy[faces].mean(axis=1), max_edge*.53)
    return np.array([len(np.unique(distinct_frames[indices])) < 3 for indices in nearby], dtype=bool)


def fit_wall(points, seeds, normals, *, furniture=False):
    """Fit an upright surface across observed heights."""
    vertical = abs(normals[:, 2]) <= .30
    if not vertical.any():
        return None
    guides = normals[vertical, :2].copy()
    guides /= np.linalg.norm(guides, axis=1, keepdims=True)
    xy = points[:, :2]
    thickness = .042 if furniture else .060
    near = abs(xy @ guides.T - np.sum(seeds[vertical, :2]*guides, axis=1)) <= thickness
    for candidate in np.argsort(-near.sum(axis=0)):
        band = near[:, candidate]
        if band.sum() < (25 if furniture else 40):
            break
        if np.ptp(points[band, 2]) < .20:
            continue
        center = points[band].mean(axis=0)
        _, _, basis = np.linalg.svd(xy[band]-center[:2], full_matrices=False)
        tangent, normal = basis
        span = (xy[band]-center[:2]) @ tangent
        if np.ptp(span) < (.32 if furniture else 2.0):
            continue
        axes = np.column_stack((np.r_[normal, 0.], np.r_[tangent, 0.], [0., 0., 1.]))
        if furniture:
            # Keep the measured tilt of backs/arms and reject skinny height strips.
            if np.percentile(points[band, 2], 85)-np.percentile(points[band, 2], 15) < .13:
                continue
            _, _, frame = np.linalg.svd(points[band]-center, full_matrices=False)
            if abs(frame[2, 2]) <= .30:
                axes = frame[[2, 0, 1]].T
        band = abs((points-center) @ axes[:, 0]) <= thickness
        if band.sum() < (25 if furniture else 40):
            continue
        return band, center, axes
    return None


def patch_mesh(points, max_edge, evidence, *, fill=1.):
    """Fit coherent surface patches before triangulation, using direct rays where available."""
    remaining = cell_centroids(points, .035)
    rng = np.random.default_rng(0)
    vertices, faces = [], []
    count = 0
    while len(remaining) >= 20:
        tree = cKDTree(remaining)
        samples = remaining[rng.choice(len(remaining), min(len(remaining), 100), replace=False)]
        _, neighbors = tree.query(samples, k=min(20, len(remaining)))
        patch = remaining[neighbors]
        centered = patch - patch.mean(axis=1, keepdims=True)
        values, basis = np.linalg.eigh(centered.transpose(0, 2, 1) @ centered)
        good = (values[:, 1] > .025*values[:, 2]) & (values[:, 0] < .21*values[:, 1])
        if not np.any(good):
            break
        normals = basis[good, :, 0]
        wall = fit_wall(remaining, samples[good], normals)
        if wall is None:
            wall = fit_wall(remaining, samples[good], normals, furniture=True)
        if wall:
            band, center, axes = wall
        else:
            bands = abs(remaining @ normals.T - np.sum(samples[good]*normals, axis=1)) <= .036
            band = bands[:, np.argmax(bands.sum(axis=0))]
            if band.sum() < 20:
                break
            center = remaining[band].mean(axis=0)
            _, _, axes = np.linalg.svd(remaining[band]-center, full_matrices=False)
            axes = axes[[2, 0, 1]].T
            band = abs((remaining-center) @ axes[:, 0]) <= .037
        offsets = remaining - center
        xy = cell_centroids(offsets[band] @ axes[:, 1:], .03)
        remaining = remaining[~band]
        try:
            candidates = Delaunay(xy).simplices
        except QhullError:
            continue
        triangles = xy[candidates]
        sides = np.linalg.norm(triangles - triangles[:, [1, 2, 0]], axis=2)
        u, v = triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0]
        area2 = abs(u[:, 0]*v[:, 1] - u[:, 1]*v[:, 0])
        longest = sides.max(axis=1)
        shape_ok = area2 >= .09*longest**2
        limit = max_edge * fill
        base = candidates[(longest <= max_edge) & shape_ok]
        links = base[free_space_mask(center, axes, xy, base, evidence, max_edge)]
        if fill > 1:
            extra = candidates[(longest > max_edge) & (longest <= limit) & shape_ok]
            near = cKDTree(xy).query(xy[extra].mean(axis=1))[0] <= min(.12, limit * .44)
            extra = extra[near]
            clear = free_space_mask(center, axes, xy, extra, evidence, limit)
            links = np.vstack((links, extra[clear]))
        if len(links):
            vertices.append(center + xy @ axes[:, 1:].T)
            faces.append(links + count)
            count += len(xy)
    rest, links = triangulate(remaining, min(.18, max_edge))
    return np.concatenate(vertices+[rest]), np.concatenate(faces+[links+count])


def face_observations(triangles, hits, frames, origins=None):
    """Require direct returns near the interior in multiple sensor frames."""
    if len(hits) == 0:
        return np.zeros(len(triangles), dtype=bool), np.zeros(len(triangles))
    barycentric = np.array([[1/3, 1/3, 1/3], [.6, .2, .2], [.2, .6, .2], [.2, .2, .6]])
    probes = barycentric @ triangles
    distance, index = cKDTree(hits).query(probes, k=list(range(1, min(12, len(hits))+1)))
    normal = np.cross(triangles[:, 1]-triangles[:, 0], triangles[:, 2]-triangles[:, 0])
    norm = np.linalg.norm(normal, axis=1)
    normal /= np.maximum(norm[:, None], 1e-12)
    off_plane = np.einsum('fpkd,fd->fpk', hits[index]-probes[:, :, None], normal)
    supported = (distance <= .040) & (abs(off_plane) <= .025)
    measured_frames = np.sort(np.where(supported, frames[index], -1).reshape(len(triangles), -1), axis=1)
    new_frame = np.diff(measured_frames, prepend=-np.ones((len(triangles), 1), dtype=int), axis=1) > 0
    observed = (norm > 1e-12) & supported.any(axis=2).all(axis=1) & (new_frame.sum(axis=1) >= 3)
    facing = np.zeros(len(triangles))
    if origins is not None:
        sight = origins[index] - hits[index]
        incidence = np.einsum('fpkd,fd->fpk', sight, normal) / np.maximum(np.linalg.norm(sight, axis=3), 1e-8)
        weights = np.where(supported, 1./(.01 + distance), 0.)
        facing = (incidence * weights).sum(axis=(1, 2)) / np.maximum(weights.sum(axis=(1, 2)), 1e-8)
    return observed, facing


def observed_faces(triangles, hits, frames):
    return face_observations(triangles, hits, frames)[0]


def smooth_surface(mesh, evidence=None):
    """Remove small bumps while pinning holes, creases and unsupported changes."""
    from trimesh.smoothing import filter_taubin, laplacian_calculation

    original = mesh.vertices.copy()
    faces = np.asarray(mesh.faces)
    normals = mesh.face_normals.copy()
    edge_count = np.bincount(mesh.edges_unique_inverse)
    boundary = mesh.edges_unique[edge_count != 2]
    adjacent = mesh.face_adjacency
    dot = np.einsum('ij,ij->i', normals[adjacent[:, 0]], normals[adjacent[:, 1]])
    creases = mesh.face_adjacency_edges[abs(dot) < np.cos(np.deg2rad(35.))]
    pinned = np.unique(np.concatenate((boundary, creases)))
    if len(pinned) == len(original):
        return

    operator = laplacian_calculation(mesh, pinned_vertices=pinned)
    vertex_normals = mesh.vertex_normals.copy()
    filter_taubin(mesh, lamb=.45, nu=.47, iterations=8, laplacian_operator=operator)
    delta = mesh.vertices - original
    # Slide along the surface normal only; tangential motion adds no smoothing.
    delta = np.einsum('ij,ij->i', delta, vertex_normals)[:, None]*vertex_normals
    delta[np.linalg.norm(delta, axis=1) < .0002] = 0.
    limit = np.minimum(1., .012 / np.maximum(np.linalg.norm(delta, axis=1), 1e-12))
    target = original + limit[:, None]*delta
    target[pinned] = original[pinned]

    moved = np.any(target != original, axis=1)
    initial_angles = np.arccos(np.clip(abs(dot), 0., 1.))
    while moved.any():
        changed = np.flatnonzero(moved[faces].any(axis=1))
        triangles = target[faces[changed]]
        cross = np.cross(triangles[:, 1]-triangles[:, 0], triangles[:, 2]-triangles[:, 0])
        stable = np.einsum('ij,ij->i', cross, normals[changed]) > 1e-10
        if evidence is not None:
            _, hits, frames = evidence
            stable &= observed_faces(triangles, hits, frames)
        # The original fit is often exactly planar; smoothing must not create a crease.
        revised = normals.copy()
        revised[changed] = cross / np.maximum(np.linalg.norm(cross, axis=1)[:, None], 1e-12)
        new_dot = np.einsum('ij,ij->i', revised[adjacent[:, 0]], revised[adjacent[:, 1]])
        new_angles = np.arccos(np.clip(abs(new_dot), 0., 1.))
        new_creases = (new_angles > initial_angles + np.deg2rad(1.)) & (initial_angles < np.deg2rad(5.))
        restore = np.unique(faces[np.r_[changed[~stable], adjacent[new_creases].ravel()]])
        if not len(restore):
            break
        target[restore] = original[restore]
        moved[restore] = False
    mesh.vertices = target


def build(source, output, max_edge, evidence=None, *, interpolated=None, smooth=False, min_component_area=0., fill=1.):
    import trimesh

    cloud = trimesh.load(source, process=False)
    points = np.asarray(cloud.vertices)
    if points.ndim != 2 or points.shape[1] != 3 or not len(points) or not np.isfinite(points).all():
        raise ValueError('Expected a nonempty cloud of finite XYZ samples')
    vertices, faces = (triangulate(points, max_edge) if evidence is None
                       else patch_mesh(points, max_edge, evidence, fill=fill))
    if not len(faces):
        raise ValueError('Point cloud does not support surface triangles at this spacing')
    triangles = vertices[faces]
    center = (points.min(axis=0) + points.max(axis=0)) / 2
    directions = center - triangles.mean(axis=1)
    directions[:, 2] = 1.
    normals = np.cross(triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0])
    flip = np.einsum('ij,ij->i', normals, directions) < 0
    if evidence is not None:
        origins, hits, frames = evidence
        observed, facing = face_observations(triangles, hits, frames, origins)
        clear_side = abs(facing) >= .12
        flip[clear_side] = facing[clear_side] < 0
    faces[flip] = faces[flip][:, [0, 2, 1]]
    layers = [(output, faces)]
    if interpolated is not None:
        if fill > 1:
            longest = np.linalg.norm(triangles-triangles[:, [1, 2, 0]], axis=2).max(axis=1)
            observed &= longest <= max_edge + 1e-9
        layers = [(output, faces[observed]), (interpolated, faces[~observed])]
    for path, layer in layers:
        mesh = trimesh.Trimesh(vertices=vertices, faces=layer, process=False)
        mesh.remove_unreferenced_vertices()
        if smooth and path == output and len(mesh.faces):
            smooth_surface(mesh, evidence if interpolated is not None else None)
        if min_component_area and path == output and len(mesh.faces):
            regions = trimesh.graph.connected_component_labels(mesh.face_adjacency, len(mesh.faces))
            area = np.bincount(regions, weights=mesh.area_faces)
            mesh.update_faces(area[regions] >= min_component_area)
            mesh.remove_unreferenced_vertices()
        mesh.export(path)
        print(f'{len(mesh.vertices)} mesh vertices; {len(mesh.faces)} triangles; {path}')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('cloud', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--max-edge', type=float, default=.18, metavar='METRES')
    parser.add_argument('--session', type=Path, help='Use measured free space from this ToF recording')
    parser.add_argument('--trajectory', type=Path, help='Replay trajectory used to align this point cloud')
    parser.add_argument('--interpolated', type=Path,
                        help='Write unsupported triangles separately; output then contains observed faces')
    parser.add_argument('--smooth', action='store_true', help='Smooth the main output while preserving its borders')
    parser.add_argument('--fill', type=float, default=1., metavar='MULTIPLIER',
                        help='Extend planar interpolation without increasing the measured-face edge limit')
    parser.add_argument('--min-component-area', type=float, default=0., metavar='SQUARE_METRES',
                        help='Drop disconnected pieces of the main output smaller than this area')
    parser.add_argument('--scene', type=Path, help='Override the session calibration or demo scene')
    parser.add_argument('--10hz', dest='ten_hz', action='store_true', help='Use the same 10 Hz selection as replay')
    args = parser.parse_args()
    if bool(args.session) != bool(args.trajectory):
        parser.error('--session and --trajectory are required together')
    if args.interpolated and (not args.session or args.interpolated.resolve() == args.output.resolve()):
        parser.error('--interpolated requires a recording and a different output path')
    limit = args.max_edge
    if not .035 < limit < np.inf:
        parser.error('Expected a finite edge limit greater than 3.5 cm')
    if not 1. <= args.fill < np.inf or (args.fill > 1. and not args.interpolated):
        parser.error('A fill multiplier greater than 1 requires separate interpolated output')
    if not 0 <= args.min_component_area < np.inf:
        parser.error('Expected a finite, nonnegative area limit')
    evidence = None
    if args.session:
        from .geometry import session_geometry
        from .replay import aligned_rays
        scene = session_geometry(args.session, args.scene)
        evidence = aligned_rays(args.session, args.trajectory, scene, ten_hz=args.ten_hz)
    build(args.cloud, args.output, limit, evidence, interpolated=args.interpolated, smooth=args.smooth,
          min_component_area=args.min_component_area, fill=args.fill)
