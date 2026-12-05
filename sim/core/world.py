from dataclasses import dataclass, field
from typing import List, Tuple, Any, Dict, Optional
import warnings

from sim.utils.collision_helpers import shapes_collide
from sim.core.sim_object import SimObject
from sim.geometry.box import Box
from sim.systems.collisions.boundary import Boundary
from sim.systems.collisions.resolver import SolverBody, resolve_collisions
from sim.systems.collisions.types import BodyState, CollisionInfo
from sim.vectors.vec2dM import to_vec2M


# world = build_world(cfg) -> { delta_t, simobjs: List[SimObject], next_iteration() }


@dataclass
class World:
    world_box: Box
    delta_t: float
    simobjs: List[SimObject]


    time: float = 0.0
    state_index: int = 0
    boundary: Optional[Boundary] = None
    log_collision_events: bool = False

    id_to_obj: Dict[str, SimObject] = field(init=False)
    pending_removal_ids: set[str] = field(init=False)

    alive_objects: List[SimObject] = field(init=False)
    _frame_collision_events: List[Dict[str, Any]] = field(init=False, default_factory=list)

    def serialize_init(self) -> dict:
        return {
            "event": "world_init",
            "world": {
                "delta_t": self.delta_t,
                "world_box": {
                    "minx": self.world_box.minx,
                    "miny": self.world_box.miny,
                    "maxx": self.world_box.maxx,
                    "maxy": self.world_box.maxy,
                }
            },
            "objects": [
                obj.to_spec_dict() for obj in self.simobjs
            ]
        }


    def serialize(self) -> dict:
        data: Dict[str, Any] = {
            "state_index": self.state_index,
            "time": self.time,
            "objects": [obj.to_state_dict() for obj in self.simobjs],
        }
        if self.log_collision_events and self._frame_collision_events:
            data["collision_events"] = list(self._frame_collision_events)
        return data


    def sync(self):
        for obj in self.simobjs:
            try:
                obj.sync()
            except Exception as e:
                msg = f"Błąd synchronizacji obiektu o ID '{obj.id}'."
                raise RuntimeError(msg) from e

    def restore_from_state(self, data: dict) -> None:
        self.state_index = data["state_index"]
        self.time = data["time"]
        self._frame_collision_events = [dict(ev) for ev in data.get("collision_events", [])]

        states_by_id = {o["id"]: o for o in data["objects"]}

        for obj in self.simobjs:
            obj.clear_frame_collisions()
            state = states_by_id.get(obj.id)
            if state is None:
                continue

            obj.positionXY = to_vec2M(*state["positionXY"])
            obj.velocityXY = to_vec2M(*state["velocityXY"])
            obj.theta = state["theta"]
            obj.omega = state["omega"]

            obj.static = state["static"]
            obj.destroyed = state["destroyed"]
            obj.removed = state["removed"]

        id_to_obj = {obj.id: obj for obj in self.simobjs}
        for ev in self._frame_collision_events:
            a_id = ev.get("a_id")
            b_id = ev.get("b_id")
            kind = ev.get("kind", "object")
            pt_raw = ev.get("point")
            n_raw = ev.get("normal")
            imp = float(ev.get("impulse", 0.0))
            pt = (float(pt_raw[0]), float(pt_raw[1])) if pt_raw is not None else None
            n = (float(n_raw[0]), float(n_raw[1])) if n_raw is not None else None

            a_obj = id_to_obj.get(a_id) if isinstance(a_id, str) else None
            if kind == "boundary":
                if a_obj is not None:
                    a_obj.record_collision(
                        CollisionInfo(
                            other_id=None,
                            kind="boundary",
                            point=pt,
                            normal=n,
                            impulse=imp,
                        )
                    )
            else:
                if a_obj is not None:
                    a_obj.record_collision(
                        CollisionInfo(
                            other_id=b_id if isinstance(b_id, str) else None,
                            kind="object",
                            point=pt,
                            normal=n,
                            impulse=imp,
                        )
                    )
                b_obj = id_to_obj.get(b_id) if isinstance(b_id, str) else None
                if b_obj is not None and pt is not None:
                    neg_n = (-n[0], -n[1]) if n is not None else None
                    b_obj.record_collision(
                        CollisionInfo(
                            other_id=a_id if isinstance(a_id, str) else None,
                            kind="object",
                            point=pt,
                            normal=neg_n,
                            impulse=imp,
                        )
                    )

        self.normalize_destroyed_removed_flags()
        self.rebuild_alive_objects()
        self.check_and_destroy_initial_collisions()
        self.compute_perception()

    def __post_init__(self):

        if not isinstance(self.world_box, Box):
            raise TypeError(f"Pole 'world_box' musi być typu Box, a nie {type(self.world_box).__name__}.")

        if not isinstance(self.delta_t, (int, float)):
            raise TypeError(f"Krok czasowy (delta_t) musi być liczbą, a nie {type(self.delta_t).__name__}.")

        if not isinstance(self.simobjs, list):
            raise TypeError(f"Pole simobjs musi być listą, a nie {type(self.simobjs).__name__}.")

        if not all(isinstance(obj, SimObject) for obj in self.simobjs):
            raise TypeError("Wszystkie elementy na liście simobjs muszą być instancjami klasy SimObject.")

        if not isinstance(self.time, (int, float)):
            raise TypeError(f"Pole 'time' musi być liczbą, a nie {type(self.time).__name__}.")

        if not isinstance(self.state_index, int):
            raise TypeError(f"Pole 'iteration' musi być liczbą całkowitą, a nie {type(self.state_index).__name__}.")

        if not (self.world_box.minx == 0 and self.world_box.miny == 0):
            raise ValueError("Pole 'world_box' musi zaczynać się od punktu (0,0).")

        if not (self.world_box.maxx > 0 and self.world_box.maxy > 0):
            raise ValueError("Pole 'boundary_point' musi leżeć w prawej górnej części układu współrzędnych.")

        if self.delta_t <= 0:
            raise ValueError(f"Krok czasowy (delta_t) musi być dodatni, a jest {self.delta_t}.")

        ids = [obj.id for obj in self.simobjs]

        if len(ids) != len(set(ids)):
            raise ValueError("Wykryto zduplikowane ID obiektów w świecie symulacji.")

        if self.time < 0:
            raise ValueError("Pole 'time' nie może być ujemne.")

        if self.state_index < 0:
            raise ValueError("Pole 'iteration' nie może być ujemne.")


        self.normalize_destroyed_removed_flags()

        self.id_to_obj = { obj.id: obj for obj in self.simobjs }

        self.pending_removal_ids = set()

        self.rebuild_alive_objects()

    def normalize_destroyed_removed_flags(self) -> None:
        for obj in self.simobjs:
            if obj.get_destroyed() or obj.get_removed():
                obj.destroy()
                obj.remove()


    def rebuild_alive_objects(self) -> None:
        self.alive_objects = [
            obj for obj in self.simobjs
            if not obj.get_destroyed() and not obj.get_removed()
        ]

    def get_simobjs(self) -> List[SimObject]:
        return self.simobjs

    def get_time(self) -> float:
        return self.time

    def get_state_index(self) -> int:
        return self.state_index

    def _record_destroy_collision(self, obj: SimObject, other: Optional[SimObject]) -> None:
        other_id = other.id if other is not None else None
        kind = "object" if other is not None else "boundary"
        obj.record_collision(
            CollisionInfo(
                other_id=other_id,
                kind=kind,
                point=None,
                normal=None,
                impulse=0.0,
            )
        )
        if self.log_collision_events:
            self._frame_collision_events.append(
                {
                    "a_id": obj.id,
                    "b_id": other_id if other_id is not None else "boundary",
                    "kind": kind,
                    "point": None,
                    "normal": None,
                    "impulse": 0.0,
                }
            )

    def _is_bounce_like(self, obj: SimObject) -> bool:
        return obj.collisionParams.mode == "bounce" or obj.static

    def check_and_destroy_initial_collisions(self) -> bool:
        simobjs: list = list(self.alive_objects)

        if not simobjs:
            return False

        self.id_to_obj = { obj.id: obj for obj in self.simobjs }

        has_bounce = any(obj.collisionParams.mode == "bounce" for obj in simobjs)
        collision_events: list[tuple[int, SimObject, SimObject | None]] = []
        n: int = len(simobjs)

        if not has_bounce:
            for i in range(n):
                obj1 = simobjs[i]
                s1 = obj1.to_moved_shape()

                if not self.world_box.intersects(s1[-1]):
                    collision_events.append((1, obj1, None))

                for j in range(i + 1, n):
                    obj2 = simobjs[j]
                    s2 = obj2.to_moved_shape()

                    if shapes_collide(s1, s2):
                        collision_events.append((2, obj1, obj2))

            collision_events.sort(key=lambda x: x[0], reverse=True)

            for _, obj1, obj2 in collision_events:
                if obj2 is None:
                    obj1.on_collision(None)
                    self._record_destroy_collision(obj1, None)
                else:
                    obj1.on_collision(obj2)
                    obj2.on_collision(obj1)
                    self._record_destroy_collision(obj1, obj2)
                    self._record_destroy_collision(obj2, obj1)
        else:
            for i in range(n):
                obj1 = simobjs[i]
                s1 = obj1.to_moved_shape()

                if not self.world_box.intersects(s1[-1]):
                    if not (obj1.collisionParams.mode == "bounce" and self.boundary is not None):
                        collision_events.append((1, obj1, None))

                for j in range(i + 1, n):
                    obj2 = simobjs[j]
                    if obj1.static and obj2.static:
                        continue
                    s2 = obj2.to_moved_shape()

                    if not shapes_collide(s1, s2):
                        continue

                    m1_bounce = obj1.collisionParams.mode == "bounce"
                    m2_bounce = obj2.collisionParams.mode == "bounce"

                    if (m1_bounce and (m2_bounce or obj2.static)) or (m2_bounce and obj1.static):
                        warnings.warn(
                            f"Początkowe nakładanie obiektów w trybie bounce: '{obj1.id}' i '{obj2.id}'.",
                            RuntimeWarning,
                            stacklevel=2,
                        )
                    elif m1_bounce and not m2_bounce:
                        collision_events.append((2, obj2, obj1))
                    elif m2_bounce and not m1_bounce:
                        collision_events.append((2, obj1, obj2))
                    else:
                        collision_events.append((2, obj1, obj2))

            collision_events.sort(key=lambda x: x[0], reverse=True)

            for _, obj1, obj2 in collision_events:
                if obj2 is None:
                    obj1.on_collision(None)
                    self._record_destroy_collision(obj1, None)
                elif obj2.collisionParams.mode == "bounce":
                    obj1.on_collision(obj2)
                    self._record_destroy_collision(obj1, obj2)
                else:
                    obj1.on_collision(obj2)
                    obj2.on_collision(obj1)
                    self._record_destroy_collision(obj1, obj2)
                    self._record_destroy_collision(obj2, obj1)

        self.pending_removal_ids = {
            obj.id
            for obj in self.simobjs
            if obj.get_destroyed() and not obj.get_removed()
        }

        self.rebuild_alive_objects()

        return not self.pending_removal_ids


    def compute_perception(self):
        self.compute_next_sensors_state()

    def compute_next_sensors_state(self):
        for obj in self.alive_objects:
            obj.sensors_next_state(self.alive_objects, self.world_box)

    def compute_next_logic_state(self):
        for obj in self.alive_objects:
            obj.logic_next_state(self.alive_objects, self.delta_t)


    def next_state(self) -> bool:
        self.state_index += 1
        for obj in self.simobjs:
            obj.clear_frame_collisions()
        self._frame_collision_events.clear()

        moved: List[Tuple[SimObject, Any]] = []
        for cid in self.pending_removal_ids:
            obj = self.id_to_obj.get(cid)
            if obj is None:
                continue
            try:
                obj.on_removed()
            except Exception as e:
                raise RuntimeError(f"Błąd podczas usuwania obiektu {cid}") from e
        self.compute_next_logic_state()
        for obj in self.alive_objects:
            if obj.physics_next_state(deltaT=self.delta_t):
                moved.append((obj, obj.to_moved_shape()))

        has_bounce = any(obj.collisionParams.mode == "bounce" for obj, _ in moved)
        n: int = len(moved)

        if not has_bounce:
            collision_events: list[tuple[int, SimObject, SimObject | None]] = []

            for i in range(n):
                obj1, s1 = moved[i]

                if not self.world_box.intersects(s1[-1]):
                    collision_events.append((1, obj1, None))

                for j in range(i + 1, n):
                    obj2, s2 = moved[j]
                    if shapes_collide(s1, s2):
                        collision_events.append((2, obj1, obj2))

            collision_events.sort(key=lambda x: x[0], reverse=True)

            for priority, obj1, obj2 in collision_events:
                if obj2 is None:
                    obj1.on_collision(None)
                    self._record_destroy_collision(obj1, None)
                else:
                    obj1.on_collision(obj2)
                    obj2.on_collision(obj1)
                    self._record_destroy_collision(obj1, obj2)
                    self._record_destroy_collision(obj2, obj1)
        else:
            solver_bodies: List[SolverBody] = []
            moved_to_solver: Dict[int, int] = {}
            solver_to_moved: Dict[int, int] = {}

            for idx, (obj, shape) in enumerate(moved):
                if obj.collisionParams.mode == "bounce" or obj.static:
                    inv_mass = 0.0 if obj.static else (1.0 / obj.bodyParams.mass)
                    inv_I = 0.0 if obj.static else (1.0 / obj.bodyParams.I)
                    s_idx = len(solver_bodies)
                    collision_parts = (
                        obj.shape.convex_parts_moved()
                        if hasattr(obj.shape, "convex_parts_moved")
                        else None
                    )
                    solver_bodies.append(
                        SolverBody(
                            obj_id=obj.id,
                            state=BodyState(
                                pos=(float(obj.positionXY[0]), float(obj.positionXY[1])),
                                vel=(float(obj.velocityXY[0]), float(obj.velocityXY[1])),
                                omega=float(obj.omega),
                                inv_mass=inv_mass,
                                inv_I=inv_I,
                            ),
                            moved_shape=shape,
                            collision_params=obj.collisionParams,
                            static=obj.static,
                            collision_parts=collision_parts,
                        )
                    )
                    moved_to_solver[idx] = s_idx
                    solver_to_moved[s_idx] = idx

            bounce_pair_indices: List[Tuple[int, int]] = []
            destroy_events: list[tuple[int, SimObject, SimObject | None]] = []

            for i in range(n):
                obj1, s1 = moved[i]

                if obj1.collisionParams.mode != "bounce" and not obj1.static:
                    if not self.world_box.intersects(s1[-1]):
                        destroy_events.append((1, obj1, None))

                for j in range(i + 1, n):
                    obj2, s2 = moved[j]
                    if obj1.static and obj2.static:
                        continue

                    m1_bounce = obj1.collisionParams.mode == "bounce"
                    m2_bounce = obj2.collisionParams.mode == "bounce"

                    if (m1_bounce and (m2_bounce or obj2.static)) or (m2_bounce and obj1.static):
                        offsets = (
                            self.boundary.pair_offsets(s1[-1], s2[-1])
                            if self.boundary is not None
                            else [(0.0, 0.0)]
                        )
                        box1 = s1[-1]
                        box2 = s2[-1]
                        if any(
                            box1.intersects(
                                Box(
                                    box2.minx + ox,
                                    box2.miny + oy,
                                    box2.maxx + ox,
                                    box2.maxy + oy,
                                )
                            )
                            for ox, oy in offsets
                        ):
                            bounce_pair_indices.append((moved_to_solver[i], moved_to_solver[j]))
                    else:
                        if shapes_collide(s1, s2):
                            if m1_bounce and not m2_bounce:
                                destroy_events.append((2, obj2, obj1))
                            elif m2_bounce and not m1_bounce:
                                destroy_events.append((2, obj1, obj2))
                            else:
                                destroy_events.append((2, obj1, obj2))

            solver_result = resolve_collisions(
                solver_bodies,
                bounce_pair_indices,
                boundary=self.boundary,
            )

            for s_idx, s_body in enumerate(solver_bodies):
                m_idx = solver_to_moved[s_idx]
                obj = moved[m_idx][0]
                if s_body.state.inv_mass > 0.0 and not obj.static:
                    obj.positionXY = to_vec2M(s_body.state.pos[0], s_body.state.pos[1])
                    obj.velocityXY = to_vec2M(s_body.state.vel[0], s_body.state.vel[1])
                    obj.omega = float(s_body.state.omega)
                    moved[m_idx] = (obj, obj.to_moved_shape())

                for info in solver_result.per_object.get(obj.id, []):
                    obj.record_collision(info)

            if self.log_collision_events:
                for ev in solver_result.events:
                    self._frame_collision_events.append(
                        {
                            "a_id": ev.a_id,
                            "b_id": ev.b_id if ev.b_id is not None else "boundary",
                            "kind": ev.kind,
                            "point": [float(ev.point[0]), float(ev.point[1])],
                            "normal": [float(ev.normal[0]), float(ev.normal[1])],
                            "impulse": float(ev.impulse),
                        }
                    )

            # Ponowne wykrycie par mieszanych destroy–bounce po korekcjach pozycji solvera
            seen_destroy_pairs = {(id(o1), id(o2)) for _, o1, o2 in destroy_events}
            for i in range(n):
                obj1, s1 = moved[i]
                m1_bounce = obj1.collisionParams.mode == "bounce"
                for j in range(i + 1, n):
                    obj2, s2 = moved[j]
                    if obj1.static and obj2.static:
                        continue
                    m2_bounce = obj2.collisionParams.mode == "bounce"
                    if not (m1_bounce ^ m2_bounce):
                        continue
                    d_obj, b_obj = (obj2, obj1) if m1_bounce else (obj1, obj2)
                    if d_obj.static or (id(d_obj), id(b_obj)) in seen_destroy_pairs:
                        continue
                    if shapes_collide(s1, s2):
                        destroy_events.append((2, d_obj, b_obj))
                        seen_destroy_pairs.add((id(d_obj), id(b_obj)))

            destroy_events.sort(key=lambda x: x[0], reverse=True)
            for _, obj1, obj2 in destroy_events:
                if obj2 is None:
                    obj1.on_collision(None)
                    self._record_destroy_collision(obj1, None)
                elif obj2.collisionParams.mode == "bounce":
                    obj1.on_collision(obj2)
                    self._record_destroy_collision(obj1, obj2)
                else:
                    obj1.on_collision(obj2)
                    obj2.on_collision(obj1)
                    self._record_destroy_collision(obj1, obj2)
                    self._record_destroy_collision(obj2, obj1)

        self.pending_removal_ids = {
            obj.id
            for obj in self.simobjs
            if obj.get_destroyed() and not obj.get_removed()
        }

        self.rebuild_alive_objects()

        self.compute_perception()
        self.time += self.delta_t

        return not (self.pending_removal_ids or moved)
