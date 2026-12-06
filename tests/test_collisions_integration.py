"""Testy integracyjne kolizji sprężystych, granic i zdarzeń kolizji (PR 4–5)."""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any, Dict

import pytest

from DSL.configs import WorldConfig
from DSL.dsl_to_dict import dsl_to_dict
from sim.builders.build_world import build_world
from sim.core.body_params import BodyParams
from sim.core.sim_object import SimObject
from sim.core.world import World
from sim.geometry.box import Box
from sim.geometry.shape import Circle, Polygon
from sim.systems.collisions.boundary import WallBoundary
from sim.systems.collisions.resolver import SolverBody, resolve_collisions
from sim.systems.collisions.types import BodyState, CollisionParams
from sim.systems.logic.logic import Logic
from sim.vectors.vec2dM import to_vec2M

SCENARIOS_DIR = Path(__file__).resolve().parent.parent / "scenarios"


def _static_logic() -> Logic:
    logic = Logic(type="static")
    logic._bind = lambda _simobj: (lambda _simobjs: (0.0, 0.0))
    return logic


def _make_ball(
    obj_id: str,
    pos: tuple[float, float],
    vel: tuple[float, float],
    *,
    r: float = 2.0,
    mass: float = 1.0,
    mode: str = "bounce",
    restitution: float = 1.0,
    static: bool = False,
) -> SimObject:
    obj = SimObject(
        id=obj_id,
        shape=Circle(r=r),
        positionXY=to_vec2M(*pos),
        velocityXY=to_vec2M(*vel),
        bodyParams=BodyParams(mass=mass, I=0.5 * mass * r * r),
        collisionParams=CollisionParams(mode=mode, restitution=restitution),  # type: ignore[arg-type]
        logic=_static_logic(),
        static=static,
    )
    return obj


def test_scenarios_simdsl_match_json() -> None:
    for name in ("bounce_two_balls", "ball_in_box"):
        p = SCENARIOS_DIR / name
        raw = dsl_to_dict((p / f"{name}.simdsl").read_text(encoding="utf-8"))
        dumped = json.loads(json.dumps(WorldConfig.model_validate(raw).model_dump(exclude_none=True)))
        expected = json.loads((p / f"{name}.json").read_text(encoding="utf-8"))
        assert dumped == expected


@pytest.mark.parametrize("e", [1.0, 0.5, 0.0])
def test_bounce_two_balls_momentum_and_energy(e: float) -> None:
    cfg: Dict[str, Any] = json.loads(
        (SCENARIOS_DIR / "bounce_two_balls" / "bounce_two_balls.json").read_text(encoding="utf-8")
    )
    for obj_cfg in cfg["objects"]:
        obj_cfg["collision"]["restitution"] = e

    world = build_world(cfg)
    world.sync()
    assert world.check_and_destroy_initial_collisions()

    b1, b2 = world.simobjs
    m1, m2 = b1.bodyParams.mass, b2.bodyParams.mass
    p0_x = m1 * b1.velocityXY[0] + m2 * b2.velocityXY[0]
    p0_y = m1 * b1.velocityXY[1] + m2 * b2.velocityXY[1]

    v_cm_x = p0_x / (m1 + m2)
    ke_cm_before = 0.5 * m1 * (b1.velocityXY[0] - v_cm_x) ** 2 + 0.5 * m2 * (b2.velocityXY[0] - v_cm_x) ** 2

    collided_step = None
    for step in range(1, 201):
        world.next_state()
        if b1.has_collided() or b2.has_collided():
            collided_step = step
            assert b1.has_collided() and b2.has_collided()
            assert b1.get_collisions()[0].other_id == b2.id
            assert b2.get_collisions()[0].other_id == b1.id
            assert b1.get_collisions()[0].kind == "object"
            assert not b1.destroyed and not b2.destroyed

    assert collided_step is not None
    # W kolejnej klatce po zderzeniu (dla e > 0 obiekty się rozchodzą -> brak kolizji)
    if e > 0.0:
        world.next_state()
        assert not b1.has_collided()
        assert b1.get_collisions() == []

    p1_x = m1 * b1.velocityXY[0] + m2 * b2.velocityXY[0]
    p1_y = m1 * b1.velocityXY[1] + m2 * b2.velocityXY[1]
    assert p1_x == pytest.approx(p0_x, abs=1e-9)
    assert p1_y == pytest.approx(p0_y, abs=1e-9)

    ke_cm_after = 0.5 * m1 * (b1.velocityXY[0] - v_cm_x) ** 2 + 0.5 * m2 * (b2.velocityXY[0] - v_cm_x) ** 2
    assert ke_cm_after == pytest.approx((e * e) * ke_cm_before, abs=1e-6)


def test_ball_in_box_thousand_steps() -> None:
    cfg = json.loads((SCENARIOS_DIR / "ball_in_box" / "ball_in_box.json").read_text(encoding="utf-8"))
    world = build_world(cfg)
    world.sync()
    assert world.check_and_destroy_initial_collisions()

    ball = world.simobjs[0]
    r = ball.shape.r
    box = world.world_box

    wall_hits = 0
    for _ in range(1000):
        world.next_state()
        assert not ball.destroyed
        assert not ball.removed
        assert box.minx + r - 1e-9 <= ball.positionXY[0] <= box.maxx - r + 1e-9
        assert box.miny + r - 1e-9 <= ball.positionXY[1] <= box.maxy - r + 1e-9
        if ball.has_collided():
            wall_hits += 1
            for c in ball.get_collisions():
                assert c.kind == "boundary"
                assert c.other_id is None

    assert wall_hits > 0
    # Po 1000 krokach w pudle z e=0 obie składowe prędkości normalne do ścian wygasły
    assert ball.velocityXY[0] == pytest.approx(0.0, abs=1e-9)
    assert ball.velocityXY[1] == pytest.approx(0.0, abs=1e-9)


def test_wall_restitution_zero_keeps_tangential_velocity() -> None:
    box = Box(0.0, 0.0, 20.0, 20.0)
    ball = _make_ball("b", (18.0, 10.0), (10.0, 4.0), r=2.0, mode="bounce", restitution=1.0)
    world = World(world_box=box, delta_t=0.05, simobjs=[ball], boundary=WallBoundary(box, restitution=0.0))
    world.sync()
    world.check_and_destroy_initial_collisions()

    world.next_state()
    assert not ball.destroyed
    assert ball.has_collided()
    assert ball.get_collisions()[0].kind == "boundary"
    assert ball.positionXY[0] <= box.maxx - 2.0 + 1e-9
    assert ball.velocityXY[0] == pytest.approx(0.0, abs=1e-9)
    assert ball.velocityXY[1] == pytest.approx(4.0, abs=1e-9)


def test_initial_bounce_overlap_warns_without_destroying() -> None:
    box = Box(0.0, 0.0, 50.0, 50.0)
    b1 = _make_ball("b1", (20.0, 20.0), (1.0, 0.0), r=3.0, mode="bounce")
    b2 = _make_ball("b2", (23.0, 20.0), (-2.0, 0.0), r=3.0, mode="bounce")
    world = World(world_box=box, delta_t=0.01, simobjs=[b1, b2], boundary=WallBoundary(box))
    world.sync()

    with pytest.warns(RuntimeWarning, match="b1.*b2"):
        ok = world.check_and_destroy_initial_collisions()

    assert ok
    assert not b1.destroyed and not b2.destroyed
    assert list(b1.velocityXY) == pytest.approx([1.0, 0.0])
    assert list(b2.velocityXY) == pytest.approx([-2.0, 0.0])


def test_bounce_outside_world_box_with_and_without_boundary() -> None:
    box = Box(0.0, 0.0, 20.0, 20.0)

    # Z boundary: obiekt bounce poza world_box nie jest niszczony ani usuwany
    b_with = _make_ball("b", (30.0, 10.0), (0.0, 0.0), r=2.0, mode="bounce")
    w_with = World(world_box=box, delta_t=0.01, simobjs=[b_with], boundary=WallBoundary(box))
    w_with.sync()
    assert w_with.check_and_destroy_initial_collisions()
    assert not b_with.destroyed and not b_with.removed
    w_with.next_state()
    assert not b_with.destroyed and not b_with.removed

    # Bez boundary: obiekt bounce na starcie poza world_box ginie jak destroy
    b_without = _make_ball("b", (30.0, 10.0), (0.0, 0.0), r=2.0, mode="bounce")
    w_without = World(world_box=box, delta_t=0.01, simobjs=[b_without], boundary=None)
    w_without.sync()
    assert not w_without.check_and_destroy_initial_collisions()
    assert b_without.destroyed


def test_mixed_destroy_and_bounce_pair() -> None:
    box = Box(0.0, 0.0, 50.0, 50.0)
    d_obj = _make_ball("d", (20.0, 20.0), (5.0, 0.0), r=2.0, mode="destroy")
    b_obj = _make_ball("b", (23.0, 20.0), (-3.0, 1.0), r=2.0, mode="bounce", restitution=1.0)
    world = World(world_box=box, delta_t=0.01, simobjs=[d_obj, b_obj], boundary=WallBoundary(box))
    world.sync()

    world.next_state()
    assert d_obj.destroyed
    assert not b_obj.destroyed
    assert not b_obj.removed
    assert d_obj.has_collided()
    assert not b_obj.has_collided()
    assert list(b_obj.velocityXY) == pytest.approx([-3.0, 1.0])


def test_bounce_against_static_obstacle() -> None:
    box = Box(0.0, 0.0, 50.0, 50.0)
    ball = _make_ball("ball", (15.9, 25.0), (20.0, 0.0), r=2.0, mode="bounce", restitution=1.0)
    wall_obs = SimObject(
        id="obs",
        shape=Polygon(points=[(-2.0, -5.0), (2.0, -5.0), (2.0, 5.0), (-2.0, 5.0)]),
        positionXY=to_vec2M(20.0, 25.0),
        velocityXY=to_vec2M(0.0, 0.0),
        bodyParams=BodyParams(mass=100.0, I=100.0),
        collisionParams=CollisionParams(restitution=1.0),
        logic=_static_logic(),
        static=True,
    )
    world = World(world_box=box, delta_t=0.01, simobjs=[ball, wall_obs], boundary=WallBoundary(box))
    world.sync()
    assert world.check_and_destroy_initial_collisions()

    world.next_state()
    assert not ball.destroyed
    assert not wall_obs.destroyed
    assert ball.has_collided()
    assert ball.velocityXY[0] < 0.0
    assert list(wall_obs.positionXY) == [20.0, 25.0]
    assert list(wall_obs.velocityXY) == [0.0, 0.0]
    assert wall_obs.omega == 0.0


def test_serialize_collision_events_and_replay_compatibility(tmp_path: Path) -> None:
    box = Box(0.0, 0.0, 40.0, 40.0)
    b1 = _make_ball("b1", (18.0, 20.0), (10.0, 0.0), r=2.0, mode="bounce", restitution=1.0)
    b2 = _make_ball("b2", (21.5, 20.0), (-10.0, 0.0), r=2.0, mode="bounce", restitution=1.0)

    world = World(
        world_box=box,
        delta_t=0.01,
        simobjs=[b1, b2],
        boundary=WallBoundary(box),
        log_collision_events=True,
    )
    world.sync()

    lines = [json.dumps(world.serialize_init())]
    # Krok 1: zderzenie -> obecne collision_events
    world.next_state()
    frame1 = world.serialize()
    assert "collision_events" in frame1
    assert len(frame1["collision_events"]) == 1
    assert frame1["collision_events"][0]["kind"] == "object"
    lines.append(json.dumps(frame1))

    # Krok 2: brak zderzenia -> brak collision_events
    world.next_state()
    frame2 = world.serialize()
    assert "collision_events" not in frame2
    lines.append(json.dumps(frame2))

    log_path = tmp_path / "test_bounce.log.jsonl"
    log_path.write_text("\n".join(lines) + "\n", encoding="utf-8")

    # Weryfikacja kompatybilności z replay.py bez uruchamiania okna GUI
    from replay import SimReplayerPy

    replayer = object.__new__(SimReplayerPy)
    raw_frames = [json.loads(line) for line in log_path.read_text(encoding="utf-8").splitlines()]
    replayer.world_init = raw_frames[0]
    replayer.raw_frames = raw_frames[1:]
    replayer.world_info = replayer.world_init.get("world", {})
    replayer.base_objects = {}
    replayer._preprocess_frames()
    assert len(replayer.frames) == 2
    assert len(replayer.frames[0]["objects"]) == 2
    assert len(replayer.frames[1]["objects"]) == 2


def test_resolver_pure_corner_and_object_wall_no_squeeze() -> None:
    box = Box(0.0, 0.0, 20.0, 20.0)
    boundary = WallBoundary(box, restitution=0.0)
    b1 = SolverBody(
        obj_id="b1",
        state=BodyState(pos=(1.5, 1.5), vel=(-5.0, -5.0), omega=0.0, inv_mass=1.0, inv_I=0.5),
        moved_shape=("circle", (1.5, 1.5), 2.0, Box(-0.5, -0.5, 3.5, 3.5)),
        collision_params=CollisionParams(mode="bounce", restitution=1.0),
    )
    res = resolve_collisions([b1], [], boundary=boundary, iterations=4)
    assert b1.state.pos[0] >= 2.0 - 1e-9
    assert b1.state.pos[1] >= 2.0 - 1e-9
    assert b1.state.vel[0] >= -1e-9
    assert b1.state.vel[1] >= -1e-9
    assert len(res.per_object["b1"]) == 2


def test_resolver_three_circles_refreshes_candidates_after_correction() -> None:
    params = CollisionParams(mode="bounce", restitution=0.5)
    a = SolverBody(
        obj_id="a",
        state=BodyState(pos=(0.0, 0.0), vel=(0.0, 0.0), omega=0.0, inv_mass=1.0, inv_I=1.0),
        moved_shape=("circle", (0.0, 0.0), 1.0, Box(-1.0, -1.0, 1.0, 1.0)),
        collision_params=params,
    )
    b = SolverBody(
        obj_id="b",
        state=BodyState(pos=(1.5, 0.0), vel=(0.0, 0.0), omega=0.0, inv_mass=1.0, inv_I=1.0),
        moved_shape=("circle", (1.5, 0.0), 1.0, Box(0.5, -1.0, 2.5, 1.0)),
        collision_params=params,
    )
    # C jest początkowo poza zasięgiem B (luka 0.05), ale korekcja A-B przesunie B na C
    c = SolverBody(
        obj_id="c",
        state=BodyState(pos=(3.55, 0.0), vel=(0.0, 0.0), omega=0.0, inv_mass=1.0, inv_I=1.0),
        moved_shape=("circle", (3.55, 0.0), 1.0, Box(2.55, -1.0, 4.55, 1.0)),
        collision_params=params,
    )

    res = resolve_collisions([a, b, c], [(0, 1)], boundary=None, iterations=4)
    pairs = {(ev.a_id, ev.b_id) for ev in res.events}
    assert ("a", "b") in pairs
    assert ("b", "c") in pairs
    assert b.state.pos[0] - a.state.pos[0] >= 2.0 - 0.05
    assert c.state.pos[0] - b.state.pos[0] >= 2.0 - 0.05
    assert c.state.pos[0] > 3.55


def test_restore_from_state_resets_or_restores_collision_events() -> None:
    o1 = _make_ball("a", (10.0, 10.0), (2.0, 0.0), r=1.0, mode="bounce", restitution=1.0)
    o2 = _make_ball("b", (12.01, 10.0), (-2.0, 0.0), r=1.0, mode="bounce", restitution=1.0)
    world = World(
        world_box=Box(0.0, 0.0, 40.0, 40.0),
        delta_t=0.01,
        simobjs=[o1, o2],
        log_collision_events=True,
    )
    world.sync()
    clean_state = world.serialize()
    assert "collision_events" not in clean_state

    world.next_state()
    collided_state = world.serialize()
    assert "collision_events" in collided_state and len(collided_state["collision_events"]) == 1

    # Odtworzenie czystej klatki nie może zostawić starych zdarzeń z poprzedniego kroku
    world.restore_from_state(clean_state)
    assert "collision_events" not in world.serialize()
    assert o1.has_collided() is False
    assert o2.has_collided() is False
    assert o1.get_collisions() == []
    assert o2.get_collisions() == []

    # Odtworzenie klatki ze zdarzeniami zachowuje je w serialize() i na obiektach
    world.restore_from_state(collided_state)
    restored = world.serialize()
    assert restored.get("collision_events") == collided_state["collision_events"]
    assert o1.has_collided() is True
    assert o2.has_collided() is True
    assert o1.get_collisions()[0].other_id == "b"
    assert o2.get_collisions()[0].other_id == "a"


def test_destroy_object_hit_after_solver_correction_is_destroyed() -> None:
    # bounce_pusher wjeżdża w bounce_mid; korekcja solvera przesuwa bounce_mid na destroy_target
    pusher = _make_ball("pusher", (10.0, 10.0), (50.0, 0.0), r=1.0, mode="bounce", restitution=1.0)
    mid = _make_ball("mid", (12.01, 10.0), (0.0, 0.0), r=1.0, mode="bounce", restitution=1.0)
    # Po korekcji w tej klatce mid zostanie przesunięty w prawo o ok. 0.195 -> x ~ 12.205,
    # więc sięgnie destroy_target przy x = 14.15 (odległość przed korekcją: 2.14 > 2.0, po: ~1.945 < 2.0)
    target = _make_ball("target", (14.15, 10.0), (0.0, 0.0), r=1.0, mode="destroy")
    world = World(
        world_box=Box(0.0, 0.0, 40.0, 40.0),
        delta_t=0.01,
        simobjs=[pusher, mid, target],
    )
    world.sync()
    world.next_state()

    assert target.get_destroyed() is True
    assert target.has_collided() is True
    assert mid.get_destroyed() is False


def test_initial_destroy_collisions_record_collision_info() -> None:
    # Gałąź bez obiektów bounce: dwa nakładające się obiekty destroy
    d1 = _make_ball("d1", (10.0, 10.0), (0.0, 0.0), r=1.0, mode="destroy")
    d2 = _make_ball("d2", (11.0, 10.0), (0.0, 0.0), r=1.0, mode="destroy")
    w1 = World(world_box=Box(0.0, 0.0, 40.0, 40.0), delta_t=0.01, simobjs=[d1, d2])
    w1.sync()
    w1.check_and_destroy_initial_collisions()
    assert d1.has_collided() is True
    assert d2.has_collided() is True
    assert d1.get_collisions()[0].other_id == "d2"
    assert d2.get_collisions()[0].other_id == "d1"

    # Gałąź z obiektem bounce: para mieszana destroy–bounce na starcie
    b = _make_ball("b", (10.0, 10.0), (0.0, 0.0), r=1.0, mode="bounce")
    d3 = _make_ball("d3", (11.0, 10.0), (0.0, 0.0), r=1.0, mode="destroy")
    w2 = World(world_box=Box(0.0, 0.0, 40.0, 40.0), delta_t=0.01, simobjs=[b, d3])
    w2.sync()
    w2.check_and_destroy_initial_collisions()
    assert d3.has_collided() is True
    assert d3.get_collisions()[0].other_id == "b"
    assert b.has_collided() is False


def test_restore_from_state_does_not_duplicate_destroyed_events() -> None:
    d1 = _make_ball("d1", (10.0, 10.0), (2.0, 0.0), r=1.0, mode="destroy")
    d2 = _make_ball("d2", (12.01, 10.0), (-2.0, 0.0), r=1.0, mode="destroy")
    world = World(
        world_box=Box(0.0, 0.0, 40.0, 40.0),
        delta_t=0.01,
        simobjs=[d1, d2],
        log_collision_events=True,
    )
    world.sync()
    world.next_state()
    collided_state = world.serialize()
    assert len(collided_state.get("collision_events", [])) == 2

    # Odtwarzamy na świeżym świecie (gdzie oba obiekty są początkowo żywe)
    d1_fresh = _make_ball("d1", (10.0, 10.0), (2.0, 0.0), r=1.0, mode="destroy")
    d2_fresh = _make_ball("d2", (12.01, 10.0), (-2.0, 0.0), r=1.0, mode="destroy")
    world2 = World(
        world_box=Box(0.0, 0.0, 40.0, 40.0),
        delta_t=0.01,
        simobjs=[d1_fresh, d2_fresh],
        log_collision_events=True,
    )
    world2.sync()
    world2.restore_from_state(collided_state)

    restored = world2.serialize()
    assert len(restored.get("collision_events", [])) == 2
    assert len(d1_fresh.get_collisions()) == 1
    assert len(d2_fresh.get_collisions()) == 1


@pytest.mark.parametrize("with_bounce", [False, True])
def test_destroy_vs_static_does_not_destroy_static(with_bounce: bool) -> None:
    # next_state(): dron(destroy) wlatuje w przeszkodę static(destroy)
    drone = _make_ball("drone", (10.0, 10.0), (5.0, 0.0), r=1.0, mode="destroy")
    wall = _make_ball("wall", (12.02, 10.0), (0.0, 0.0), r=1.0, mode="destroy", static=True)
    objs = [drone, wall]
    if with_bounce:
        objs.append(_make_ball("bouncer", (30.0, 30.0), (0.0, 0.0), r=1.0, mode="bounce"))

    world = World(world_box=Box(0.0, 0.0, 40.0, 40.0), delta_t=0.01, simobjs=objs)
    world.sync()
    world.next_state()

    assert drone.get_destroyed() is True
    assert drone.has_collided() is True
    assert wall.get_destroyed() is False
    assert wall.get_removed() is False
    assert wall.has_collided() is True
    assert "wall" not in world.pending_removal_ids
    assert "drone" in world.pending_removal_ids


@pytest.mark.parametrize("with_bounce", [False, True])
def test_initial_destroy_vs_static_does_not_destroy_static(with_bounce: bool) -> None:
    # check_and_destroy_initial_collisions(): nakładanie drone(destroy) i static(destroy) na starcie
    drone = _make_ball("drone", (10.0, 10.0), (0.0, 0.0), r=1.0, mode="destroy")
    wall = _make_ball("wall", (11.0, 10.0), (0.0, 0.0), r=1.0, mode="destroy", static=True)
    objs = [drone, wall]
    if with_bounce:
        objs.append(_make_ball("bouncer", (30.0, 30.0), (0.0, 0.0), r=1.0, mode="bounce"))

    world = World(world_box=Box(0.0, 0.0, 40.0, 40.0), delta_t=0.01, simobjs=objs)
    world.sync()
    world.check_and_destroy_initial_collisions()

    assert drone.get_destroyed() is True
    assert drone.has_collided() is True
    assert wall.get_destroyed() is False
    assert wall.has_collided() is True
    assert "wall" not in world.pending_removal_ids
    assert "drone" in world.pending_removal_ids


def test_static_static_pair_skipped_without_bounce() -> None:
    s1 = _make_ball("s1", (10.0, 10.0), (0.0, 0.0), r=1.0, mode="destroy", static=True)
    s2 = _make_ball("s2", (11.0, 10.0), (0.0, 0.0), r=1.0, mode="destroy", static=True)
    world = World(world_box=Box(0.0, 0.0, 40.0, 40.0), delta_t=0.01, simobjs=[s1, s2])
    world.sync()
    world.check_and_destroy_initial_collisions()
    world.next_state()

    assert s1.get_destroyed() is False
    assert s2.get_destroyed() is False
    assert s1.has_collided() is False
    assert s2.has_collided() is False
