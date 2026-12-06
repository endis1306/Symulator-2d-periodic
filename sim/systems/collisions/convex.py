"""Rozkład wielokątów prostych na części wypukłe (ear clipping + Hertel-Mehlhorn)."""

from __future__ import annotations

from typing import List, Sequence, Tuple

from sim.vectors.vec2d import Vec

_EPS = 1e-9


def _cross(a: Vec, b: Vec, c: Vec) -> float:
    """Iloczyn wektorowy (b - a) x (c - a)."""
    return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])


def signed_area(points: Sequence[Vec]) -> float:
    """Pole ze znakiem (dodatnie dla kolejności CCW)."""
    n = len(points)
    if n < 3:
        return 0.0
    area2 = 0.0
    for i in range(n):
        x1, y1 = points[i]
        x2, y2 = points[(i + 1) % n]
        area2 += x1 * y2 - x2 * y1
    return 0.5 * area2


def polygon_area(points: Sequence[Vec]) -> float:
    """Pole powierzchni wielokąta."""
    return abs(signed_area(points))


def is_convex(points: Sequence[Vec], eps: float = _EPS) -> bool:
    """Sprawdza, czy wielokąt prosty jest wypukły (obsługuje CCW i CW)."""
    n = len(points)
    if n < 3:
        return False
    area = signed_area(points)
    if abs(area) <= eps:
        return False
    ccw = area > 0.0
    for i in range(n):
        a = points[i]
        b = points[(i + 1) % n]
        c = points[(i + 2) % n]
        cr = _cross(a, b, c)
        if ccw:
            if cr < -eps:
                return False
        else:
            if cr > eps:
                return False
    return True


def _point_in_triangle_ccw(
    p: Vec, a: Vec, b: Vec, c: Vec, eps: float = 1e-12
) -> bool:
    """Sprawdza, czy punkt p leży wewnątrz lub na brzegu trójkąta CCW (a, b, c)."""
    return (
        _cross(a, b, p) >= -eps
        and _cross(b, c, p) >= -eps
        and _cross(c, a, p) >= -eps
    )


def _triangulate_ear_clipping_indices(
    pts: Sequence[Vec], eps: float = 1e-12
) -> List[Tuple[int, int, int]]:
    """Triangulacja wielokąta prostego CCW metodą obcinania uszu (ear clipping)."""
    n = len(pts)
    if n < 3:
        raise ValueError("Wielokąt musi mieć co najmniej 3 wierzchołki.")
    if n == 3:
        return [(0, 1, 2)]

    indices = list(range(n))
    triangles: List[Tuple[int, int, int]] = []

    while len(indices) > 3:
        m = len(indices)
        ear_found = False

        for strict in (True, False):
            for pos in range(m):
                i_prev = indices[(pos - 1) % m]
                i_curr = indices[pos]
                i_next = indices[(pos + 1) % m]

                a, b, c = pts[i_prev], pts[i_curr], pts[i_next]
                cr = _cross(a, b, c)
                if strict:
                    if cr <= eps:
                        continue
                else:
                    if cr < -1e-9:
                        continue

                has_inside = False
                for k_pos in range(m):
                    if k_pos in ((pos - 1) % m, pos, (pos + 1) % m):
                        continue
                    if _point_in_triangle_ccw(pts[indices[k_pos]], a, b, c, eps=eps):
                        has_inside = True
                        break

                if not has_inside:
                    triangles.append((i_prev, i_curr, i_next))
                    del indices[pos]
                    ear_found = True
                    break

            if ear_found:
                break

        if not ear_found:
            raise ValueError(
                "Nie udało się przeprowadzić triangulacji wielokąta (możliwe samoprzecięcie)."
            )

    triangles.append((indices[0], indices[1], indices[2]))
    return triangles


def _merge_hertel_mehlhorn(
    pts: Sequence[Vec],
    triangles: Sequence[Tuple[int, int, int]],
    eps: float = _EPS,
) -> List[List[int]]:
    """Łączy trójkąty w większe części wypukłe algorytmem Hertela-Mehlhorna."""
    parts: List[List[int]] = [list(tri) for tri in triangles]

    merged_any = True
    while merged_any:
        merged_any = False
        num_parts = len(parts)
        for p_idx in range(num_parts):
            p = parts[p_idx]
            plen = len(p)
            for i in range(plen):
                u = p[i]
                v = p[(i + 1) % plen]

                for q_idx in range(p_idx + 1, num_parts):
                    q = parts[q_idx]
                    qlen = len(q)
                    match_j = -1
                    for j in range(qlen):
                        if q[j] == v and q[(j + 1) % qlen] == u:
                            match_j = j
                            break
                    if match_j == -1:
                        continue

                    p_rot = p[i + 1 :] + p[: i + 1]
                    q_rot = q[match_j + 1 :] + q[: match_j + 1]
                    candidate = p_rot + q_rot[1:-1]

                    if is_convex([pts[k] for k in candidate], eps=eps):
                        parts[p_idx] = candidate
                        parts.pop(q_idx)
                        merged_any = True
                        break

                if merged_any:
                    break
            if merged_any:
                break

    return parts


def decompose_convex(
    points: Sequence[Vec],
    eps: float = _EPS,
) -> List[List[Vec]]:
    """Rozkłada wielokąt prosty na listę wypukłych wielokątów w kolejności CCW.

    Jeśli wielokąt jest już wypukły, zwraca jednoelementową listę z jego kopią CCW.
    """
    n = len(points)
    if n < 3:
        raise ValueError("Wielokąt musi mieć co najmniej 3 wierzchołki.")

    pts: List[Vec] = [(float(p[0]), float(p[1])) for p in points]
    if signed_area(pts) < 0.0:
        pts.reverse()

    if is_convex(pts, eps=eps):
        return [pts]

    triangles = _triangulate_ear_clipping_indices(pts)
    merged_indices = _merge_hertel_mehlhorn(pts, triangles, eps=eps)
    return [[pts[k] for k in part] for part in merged_indices]


__all__ = [
    "decompose_convex",
    "is_convex",
    "polygon_area",
    "signed_area",
]
