import json
import pytest
from pydantic import ValidationError

from DSL.configs import (
    BodyParamsConfig,
    BoundaryConfig,
    CollisionConfig,
    SimObjectConfig,
    WorldConfig,
)
from DSL.dsl_to_validated_json import convert_dsl_to_json
from sim.builders.build_world import build_boundary
from sim.builders.collision_params_builder import build_collision_params
from sim.builders.sim_object_builder import build_simobject
from sim.core.body_params import BodyParams
from sim.core.sim_object import SimObject
from sim.geometry.shape import Circle
from sim.systems.collisions.types import CollisionInfo, CollisionParams


def _minimal_obj_dict(collision=None):
    data = {
        "id": "ball",
        "shape": {"type": "circle", "r": 2.0},
        "positionXY": [10.0, 10.0],
        "velocityXY": [1.0, 0.0],
        "bodyParams": {
            "drag_lin_forward": 0.0,
            "drag_lin_side": 0.0,
            "drag_rot": 0.0,
            "I": 1.0,
            "mass": 2.0,
        },
        "logic": {"type": "static", "params": {}},
    }
    if collision is not None:
        data["collision"] = collision
    return data


def test_collision_config_defaults_and_forbid_extra():
    cfg = CollisionConfig()
    assert cfg.mode == "destroy"
    assert cfg.restitution == 0.0
    assert cfg.friction == 0.0

    bounce_cfg = CollisionConfig(mode="bounce", restitution=0.8, friction=0.1)
    assert bounce_cfg.mode == "bounce"
    assert bounce_cfg.restitution == 0.8
    assert bounce_cfg.friction == 0.1

    with pytest.raises(ValidationError):
        CollisionConfig(mode="bounce", unknown_key=123)

    with pytest.raises(ValidationError):
        CollisionConfig(restitution=1.5)

    with pytest.raises(ValidationError):
        CollisionConfig(friction=-0.1)


def test_body_params_config_allows_zero_linear_drag():
    bp = BodyParamsConfig(
        drag_lin_forward=0.0,
        drag_lin_side=0.0,
        drag_rot=0.0,
        I=1.0,
        mass=1.0,
    )
    assert bp.drag_lin_forward == 0.0
    assert bp.drag_lin_side == 0.0


def test_boundary_config_validation():
    b_walls = BoundaryConfig(type="walls", restitution=0.0)
    assert b_walls.type == "walls"
    assert b_walls.restitution == 0.0

    with pytest.raises(ValidationError, match="niezaimplementowane"):
        BoundaryConfig(type="torus", restitution=0.0)

    with pytest.raises(ValidationError, match="restitution=0.0"):
        BoundaryConfig(type="walls", restitution=0.5)

    with pytest.raises(ValidationError):
        BoundaryConfig(type="walls", extra_field=True)


def test_world_config_model_dump_excludes_none_and_dsl_conversion(tmp_path):
    dsl_text = """
world {
  delta_t: 0.01;
  iterations: 10;
  boundary_point: [100, 80];
  log_file: "out.log.jsonl";
  object "obj1" {
    shape: circle(r=2.0);
    bodyParams {
      drag_lin_forward: 0.0;
      drag_lin_side: 0.0;
      I: 1.0;
      mass: 1.0;
    }
    logic: static();
  }
}
"""
    dsl_path = tmp_path / "scene.simdsl"
    json_path = tmp_path / "scene.json"
    dsl_path.write_text(dsl_text, encoding="utf-8")

    convert_dsl_to_json(dsl_path, json_path, validate=True)
    parsed = json.loads(json_path.read_text(encoding="utf-8"))
    assert "boundary" not in parsed
    assert "collision" not in parsed["objects"][0]


def test_dsl_with_collision_and_boundary_blocks(tmp_path):
    dsl_text = """
world {
  delta_t: 0.01;
  iterations: 10;
  boundary_point: [100, 80];
  log_file: "out.log.jsonl";
  boundary {
    type: "walls";
    restitution: 0.0;
  }
  object "ball" {
    shape: circle(r=2.0);
    bodyParams {
      drag_lin_forward: 0.0;
      drag_lin_side: 0.0;
      I: 1.0;
      mass: 1.0;
    }
    collision {
      mode: "bounce";
      restitution: 0.8;
    }
    logic: static();
  }
}
"""
    dsl_path = tmp_path / "bounce.simdsl"
    json_path = tmp_path / "bounce.json"
    dsl_path.write_text(dsl_text, encoding="utf-8")

    convert_dsl_to_json(dsl_path, json_path, validate=True)
    parsed = json.loads(json_path.read_text(encoding="utf-8"))
    assert parsed["boundary"] == {"type": "walls", "restitution": 0.0}
    assert parsed["objects"][0]["collision"] == {
        "mode": "bounce",
        "restitution": 0.8,
        "friction": 0.0,
    }


def test_build_collision_params_and_simobject():
    assert build_collision_params({}) == CollisionParams()
    assert build_collision_params({"collision": None}) == CollisionParams()

    cp = build_collision_params({"collision": {"mode": "bounce", "restitution": 0.75, "friction": 0.2}})
    assert cp == CollisionParams(mode="bounce", restitution=0.75, friction=0.2)

    with pytest.raises(ValueError):
        build_collision_params({"collision": {"mode": "invalid"}})

    with pytest.raises(ValueError):
        build_collision_params({"collision": {"restitution": 1.2}})

    with pytest.raises(ValueError):
        build_simobject(_minimal_obj_dict(collision={"mode": "bounce", "restituton": 0.8}))

    # Bezpośrednia walidacja CollisionParams: oba końce [0, 1] dozwolone, poza zakresem odrzucane
    assert CollisionParams(restitution=0.0).restitution == 0.0
    assert CollisionParams(restitution=1.0).restitution == 1.0
    for bad_e in (-0.1, 1.01, float("nan")):
        with pytest.raises(ValueError):
            CollisionParams(restitution=bad_e)

    obj_default = build_simobject(_minimal_obj_dict())
    assert obj_default.collisionParams == CollisionParams()

    obj_bounce = build_simobject(_minimal_obj_dict(collision={"mode": "bounce", "restitution": 0.5}))
    assert obj_bounce.collisionParams == CollisionParams(mode="bounce", restitution=0.5, friction=0.0)


def test_build_boundary_validation():
    assert build_boundary({}) is None
    assert build_boundary({"boundary": None}) is None

    with pytest.raises(ValueError, match="niezaimplementowane"):
        build_boundary({"boundary": {"type": "torus"}})

    with pytest.raises(ValueError, match="restitution=0.0"):
        build_boundary({"boundary": {"type": "walls", "restitution": 0.5}})


def test_simobject_to_spec_dict_conditional_collision():
    obj_destroy = SimObject(id="d", shape=Circle(1.0), bodyParams=BodyParams())
    assert "collision" not in obj_destroy.to_spec_dict()

    obj_bounce = SimObject(
        id="b",
        shape=Circle(1.0),
        bodyParams=BodyParams(),
        collisionParams=CollisionParams(mode="bounce", restitution=0.6, friction=0.1),
    )
    spec = obj_bounce.to_spec_dict()
    assert spec["collision"] == {"mode": "bounce", "restitution": 0.6, "friction": 0.1}


def test_simobject_frame_collisions_api():
    obj = SimObject(id="b", shape=Circle(1.0), bodyParams=BodyParams())
    assert obj.has_collided() is False
    assert obj.get_collisions() == []

    info = CollisionInfo(other_id="wall", kind="boundary", point=(0.0, 5.0), normal=(1.0, 0.0), impulse=3.5)
    obj.record_collision(info)
    assert obj.has_collided() is True
    collisions = obj.get_collisions()
    assert collisions == [info]

    # Mutating returned list does not mutate internal state
    collisions.clear()
    assert obj.has_collided() is True

    obj.clear_frame_collisions()
    assert obj.has_collided() is False
    assert obj.get_collisions() == []
