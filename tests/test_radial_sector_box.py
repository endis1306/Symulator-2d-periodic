import math
import pytest

from sim.core.body_params import BodyParams
from sim.core.sim_object import SimObject
from sim.geometry.shape import Circle, RadialSector
from sim.systems.logic.logic import Logic
from sim.systems.sensors.sensor import Sensor
from sim.systems.sensors.sensors_control import SensorsControl
from sim.vectors.vec2dM import to_vec2M


class _DummyParent:
    def __init__(self, pos, theta: float) -> None:
        self.positionXY = to_vec2M(pos[0], pos[1])
        self.theta = float(theta)

    def get_positionXY(self):
        return self.positionXY

    def get_theta(self) -> float:
        return self.theta


def _make_simobject(
    x: float, y: float, theta: float, obj_id: str, r: float = 0.5, sensors=None
) -> SimObject:
    logic = Logic(type="static")
    logic._bind = lambda _simobj: (lambda _simobjs: (0.0, 0.0))
    return SimObject(
        id=obj_id,
        shape=Circle(r=r),
        positionXY=to_vec2M(x, y),
        velocityXY=to_vec2M(0.0, 0.0),
        theta=theta,
        bodyParams=BodyParams(mass=1.0, I=1.0),
        logic=logic,
        sensorsControl=SensorsControl(sensors=sensors or []),
    )


@pytest.mark.parametrize("theta", [0.0, math.pi / 2.0, math.pi, -math.pi / 2.0, 3.0 * math.pi / 4.0])
@pytest.mark.parametrize("offset_theta", [0.0, 0.37, -0.8])
@pytest.mark.parametrize("fov", [0.0, math.pi / 2.0, math.pi, 2.0 * math.pi])
def test_radial_sector_box_contains_center_and_all_arc_points(
    theta: float, offset_theta: float, fov: float
) -> None:
    cx, cy = 12.0, -5.0
    r = 10.0
    rs = RadialSector(rays_count=9, max_range=r, fov=fov, offset_theta=offset_theta)
    rs.sync(_DummyParent((cx, cy), theta))

    _, center, max_range, _, box = rs.moved()
    assert max_range == r
    eps = 1e-9

    # Środek musi mieścić się w AABB
    assert box.minx - eps <= center[0] <= box.maxx + eps
    assert box.miny - eps <= center[1] <= box.maxy + eps

    # Gęsto próbkowane punkty łuku w rozwiniętym przedziale muszą mieścić się w AABB
    a_start = theta + offset_theta - fov / 2.0
    a_end = theta + offset_theta + fov / 2.0
    samples = 72 if fov > 0.0 else 1
    for i in range(samples + 1):
        t = i / samples if samples > 0 else 0.0
        ang = a_start + t * (a_end - a_start)
        px = cx + r * math.cos(ang)
        py = cy + r * math.sin(ang)
        assert box.minx - eps <= px <= box.maxx + eps, f"Brak punktu łuku x={px} dla theta={theta}, offset={offset_theta}, fov={fov}"
        assert box.miny - eps <= py <= box.maxy + eps, f"Brak punktu łuku y={py} dla theta={theta}, offset={offset_theta}, fov={fov}"


def test_sensor_detects_target_across_pi_wrap() -> None:
    max_range = 10.0
    rs = RadialSector(rays_count=5, max_range=max_range, fov=math.pi / 2.0)
    sensor = Sensor("s_pi", detection_shape=rs)
    parent = _make_simobject(0.0, 0.0, theta=math.pi, obj_id="parent", sensors=[sensor])
    parent.sync()

    # Cel na osi -X w odległości 0.9 * max_range
    target = _make_simobject(-0.9 * max_range, 0.0, theta=0.0, obj_id="target", r=0.5)
    target.sync()

    res = sensor.scan([target])
    assert res is not None
    assert any(item[1] == pytest.approx(8.5, abs=1e-5) for item in res)


def test_sensor_full_2pi_fov_detects_target_behind_parent() -> None:
    max_range = 10.0
    rs = RadialSector(rays_count=9, max_range=max_range, fov=2.0 * math.pi)
    sensor = Sensor("s_360", detection_shape=rs)
    parent = _make_simobject(0.0, 0.0, theta=0.0, obj_id="parent", sensors=[sensor])
    parent.sync()

    # Cel za plecami (na osi -X) przy theta=0
    target = _make_simobject(-0.9 * max_range, 0.0, theta=0.0, obj_id="behind", r=0.5)
    target.sync()

    res = sensor.scan([target])
    assert res is not None
    assert any(item[1] == pytest.approx(8.5, abs=1e-5) for item in res)
