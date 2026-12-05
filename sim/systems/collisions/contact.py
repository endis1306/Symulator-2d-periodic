import math
from typing import Any, List, Optional, Tuple

from sim.geometry.box import Box
from sim.systems.collisions.convex import decompose_convex, is_convex
from sim.systems.collisions.types import Contact
from sim.utils.collision_helpers import point_in_poly, project_polygon
from sim.vectors.vec2d import Vec, vec_dot

_EPS = 1e-12


def _closest_point_on_segment(p: Vec, a: Vec, b: Vec) -> Vec:
    ax, ay = a
    bx, by = b
    abx = bx - ax
    aby = by - ay
    denom = abx * abx + aby * aby
    if denom <= _EPS:
        return float(ax), float(ay)
    t = ((p[0] - ax) * abx + (p[1] - ay) * aby) / denom
    t = max(0.0, min(1.0, t))
    return ax + abx * t, ay + aby * t


def _contact_circle_circle(
    pos_a: Any, r_a: float, pos_b: Any, r_b: float
) -> Optional[Contact]:
    ax, ay = float(pos_a[0]), float(pos_a[1])
    bx, by = float(pos_b[0]), float(pos_b[1])
    dx = bx - ax
    dy = by - ay
    dist = math.hypot(dx, dy)
    depth = (r_a + r_b) - dist
    if depth <= 0.0:
        return None

    if dist > _EPS:
        nx, ny = dx / dist, dy / dist
    else:
        nx, ny = 1.0, 0.0

    dist_to_contact = r_a - 0.5 * depth
    point: Vec = (ax + nx * dist_to_contact, ay + ny * dist_to_contact)
    return Contact(normal=(nx, ny), depth=depth, point=point)


def _contact_circle_polygon(
    center: Any,
    r: float,
    points: List[Vec],
    edges: List[Tuple[Vec, Vec]],
) -> Optional[Contact]:
    cx, cy = float(center[0]), float(center[1])
    c_vec: Vec = (cx, cy)

    if point_in_poly(c_vec, points):
        best_d_edge = float("inf")
        best_n_out: Optional[Vec] = None
        for a, b in edges:
            ex = b[0] - a[0]
            ey = b[1] - a[1]
            elen = math.hypot(ex, ey)
            if elen <= _EPS:
                continue
            # Wielokąt jest CCW, więc (ey, -ex) / elen to normalna zewnętrzna.
            nx_out = ey / elen
            ny_out = -ex / elen
            signed_dist = (cx - a[0]) * nx_out + (cy - a[1]) * ny_out
            d_edge = max(0.0, -signed_dist)
            if d_edge < best_d_edge:
                best_d_edge = d_edge
                best_n_out = (nx_out, ny_out)

        if best_n_out is None:
            return None

        # Normalna kontaktu wskazuje od koła (A) do wielokąta (B), czyli -n_out.
        normal: Vec = (-best_n_out[0], -best_n_out[1])
        depth = r + best_d_edge
        point: Vec = (
            cx + best_n_out[0] * best_d_edge,
            cy + best_n_out[1] * best_d_edge,
        )
        return Contact(normal=normal, depth=depth, point=point)

    min_dist_sq = float("inf")
    closest_pt: Optional[Vec] = None
    for a, b in edges:
        pt = _closest_point_on_segment(c_vec, a, b)
        dx = pt[0] - cx
        dy = pt[1] - cy
        d_sq = dx * dx + dy * dy
        if d_sq < min_dist_sq:
            min_dist_sq = d_sq
            closest_pt = pt

    if closest_pt is None:
        return None

    dist = math.sqrt(min_dist_sq)
    depth = r - dist
    if depth <= 0.0:
        return None

    if dist > _EPS:
        normal = ((closest_pt[0] - cx) / dist, (closest_pt[1] - cy) / dist)
    else:
        normal = (1.0, 0.0)

    return Contact(normal=normal, depth=depth, point=closest_pt)


def _polygon_centroid(points: List[Vec]) -> Vec:
    n = len(points)
    sx = sum(p[0] for p in points)
    sy = sum(p[1] for p in points)
    return sx / n, sy / n


def _sat_axes(edges: List[Tuple[Vec, Vec]]) -> List[Vec]:
    axes: List[Vec] = []
    for a, b in edges:
        ex = b[0] - a[0]
        ey = b[1] - a[1]
        elen = math.hypot(ex, ey)
        if elen > _EPS:
            axes.append((ey / elen, -ex / elen))
    return axes


def _pick_poly_contact_point(
    points_a: List[Vec],
    points_b: List[Vec],
    normal: Vec,
) -> Vec:
    tol = 1e-6
    dots_a = [vec_dot(p, normal) for p in points_a]
    max_a = max(dots_a)
    sup_a = [p for p, d in zip(points_a, dots_a) if d >= max_a - tol]

    dots_b = [vec_dot(p, normal) for p in points_b]
    min_b = min(dots_b)
    sup_b = [p for p, d in zip(points_b, dots_b) if d <= min_b + tol]

    in_a = [p for p in sup_a if point_in_poly(p, points_b)]
    in_b = [p for p in sup_b if point_in_poly(p, points_a)]

    candidates = in_a + in_b
    if not candidates:
        candidates = sup_a + sup_b

    n = len(candidates)
    return (
        sum(p[0] for p in candidates) / n,
        sum(p[1] for p in candidates) / n,
    )


def _contact_polygon_polygon(
    points_a: List[Vec],
    edges_a: List[Tuple[Vec, Vec]],
    points_b: List[Vec],
    edges_b: List[Tuple[Vec, Vec]],
) -> Optional[Contact]:
    axes = _sat_axes(edges_a) + _sat_axes(edges_b)
    if not axes:
        return None

    min_overlap = float("inf")
    best_axis: Optional[Vec] = None

    for axis in axes:
        min_a, max_a = project_polygon(axis, points_a)
        min_b, max_b = project_polygon(axis, points_b)
        d_pos = max_a - min_b
        d_neg = max_b - min_a
        if d_pos <= 0.0 or d_neg <= 0.0:
            return None
        if d_pos <= d_neg:
            overlap = d_pos
            sep_axis = axis
        else:
            overlap = d_neg
            sep_axis = (-axis[0], -axis[1])
        if overlap < min_overlap:
            min_overlap = overlap
            best_axis = sep_axis

    if best_axis is None:
        return None

    point = _pick_poly_contact_point(points_a, points_b, best_axis)
    return Contact(normal=best_axis, depth=min_overlap, point=point)


def _polygon_convex_parts(
    points: List[Vec],
    edges: List[Tuple[Vec, Vec]],
    box: Box,
) -> List[Tuple[List[Vec], List[Tuple[Vec, Vec]], Box]]:
    if is_convex(points):
        return [(points, edges, box)]

    result: List[Tuple[List[Vec], List[Tuple[Vec, Vec]], Box]] = []
    for part_pts in decompose_convex(points):
        n = len(part_pts)
        part_edges = [(part_pts[i], part_pts[(i + 1) % n]) for i in range(n)]
        part_box = Box.from_points(part_pts)
        result.append((part_pts, part_edges, part_box))
    return result


def _contact_circle_polygon_any(
    center: Any,
    r: float,
    circle_box: Box,
    points: List[Vec],
    edges: List[Tuple[Vec, Vec]],
    poly_box: Box,
) -> Optional[Contact]:
    parts = _polygon_convex_parts(points, edges, poly_box)
    if len(parts) == 1:
        return _contact_circle_polygon(center, r, parts[0][0], parts[0][1])

    best: Optional[Contact] = None
    for part_pts, part_edges, part_box in parts:
        if not circle_box.intersects(part_box):
            continue
        c = _contact_circle_polygon(center, r, part_pts, part_edges)
        if c is not None and (best is None or c.depth > best.depth):
            best = c
    return best


def _contact_polygon_polygon_any(
    points_a: List[Vec],
    edges_a: List[Tuple[Vec, Vec]],
    box_a: Box,
    points_b: List[Vec],
    edges_b: List[Tuple[Vec, Vec]],
    box_b: Box,
) -> Optional[Contact]:
    parts_a = _polygon_convex_parts(points_a, edges_a, box_a)
    parts_b = _polygon_convex_parts(points_b, edges_b, box_b)
    if len(parts_a) == 1 and len(parts_b) == 1:
        return _contact_polygon_polygon(
            parts_a[0][0], parts_a[0][1], parts_b[0][0], parts_b[0][1]
        )

    best: Optional[Contact] = None
    for pts_a, ed_a, pbox_a in parts_a:
        for pts_b, ed_b, pbox_b in parts_b:
            if not pbox_a.intersects(pbox_b):
                continue
            c = _contact_polygon_polygon(pts_a, ed_a, pts_b, ed_b)
            if c is not None and (best is None or c.depth > best.depth):
                best = c
    return best


def compute_contact(
    moved_a: Tuple[Any, ...],
    moved_b: Tuple[Any, ...],
) -> Optional[Contact]:
    """
    Oblicza kontakt (normalna od A do B, głębokość > 0, punkt w świecie)
    dla pary kształtów zwróconych przez Shape.moved().
    Dla wielokątów niewypukłych rozkłada kształt na części wypukłe i wybiera
    kontakt o największej głębokości.
    """
    type_a = moved_a[0]
    type_b = moved_b[0]

    box_a: Box = moved_a[-1]
    box_b: Box = moved_b[-1]

    if not box_a.intersects(box_b):
        return None

    if type_a == "circle" and type_b == "circle":
        return _contact_circle_circle(moved_a[1], moved_a[2], moved_b[1], moved_b[2])

    if type_a == "circle" and type_b == "polygon":
        return _contact_circle_polygon_any(
            moved_a[1], moved_a[2], box_a, moved_b[1], moved_b[2], box_b
        )

    if type_a == "polygon" and type_b == "circle":
        c = _contact_circle_polygon_any(
            moved_b[1], moved_b[2], box_b, moved_a[1], moved_a[2], box_a
        )
        if c is None:
            return None
        return Contact(
            normal=(-c.normal[0], -c.normal[1]),
            depth=c.depth,
            point=c.point,
        )

    if type_a == "polygon" and type_b == "polygon":
        return _contact_polygon_polygon_any(
            moved_a[1], moved_a[2], box_a, moved_b[1], moved_b[2], box_b
        )

    return None


__all__ = ["Contact", "compute_contact"]
