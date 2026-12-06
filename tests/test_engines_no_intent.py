import math

from sim.core.body_params import BodyParams
from sim.core.sim_object import SimObject
from sim.core.world import World
from sim.geometry.box import Box
from sim.geometry.shape import Circle
from sim.systems.engines.engines_control import EnginesControl
from sim.systems.engines.midle_lewel_control import midle_lewel_control12
from sim.systems.engines.rotor import Rotor
from sim.systems.logic.logic import Logic
from sim.vectors.vec2dM import to_vec2M


def test_engines_with_static_logic_stay_still_for_200_steps() -> None:
    rotors = [
        Rotor(
            id="left",
            rotor_omega_max=100.0,
            tau_motor=0.05,
            k_thrust=0.002,
            angle_offset=0.0,
            position_local=(-0.5, 0.5),
        ),
        Rotor(
            id="right",
            rotor_omega_max=100.0,
            tau_motor=0.05,
            k_thrust=0.002,
            angle_offset=0.0,
            position_local=(-0.5, -0.5),
        ),
    ]
    logic = Logic(type="static")
    logic._bind = lambda _simobj: (lambda _simobjs: (0.0, 0.0))
    obj = SimObject(
        id="drone_idle",
        shape=Circle(r=2.0),
        positionXY=to_vec2M(20.0, 20.0),
        velocityXY=to_vec2M(0.0, 0.0),
        theta=1.2,  # różny od 0, żeby dawny błąd atan2(0,0)=0 od razu go obracał
        omega=0.0,
        bodyParams=BodyParams(mass=1.0, I=1.0, drag_lin_forward=0.1, drag_lin_side=0.1, drag_rot=0.1),
        enginesControl=EnginesControl(engines=rotors),
        logic=logic,
    )
    world = World(world_box=Box(0.0, 0.0, 100.0, 100.0), delta_t=0.01, simobjs=[obj])
    world.sync()

    for _ in range(200):
        world.next_state()

    speed = math.hypot(obj.velocityXY[0], obj.velocityXY[1])
    assert speed < 1e-9
    assert obj.theta == 1.2
    assert abs(obj.omega) < 1e-9


def test_no_intent_mode_rate_limits_and_damps_omega_without_jump() -> None:
    dt = 0.01
    state = {
        "mode": "active",
        "u_thrust": 0.4,
        "u_yaw": 0.2,
        "u_yaw_filtered": 0.2,
        "vel_side_filtered": 0.5,
        "prev_vel_err": 0.3,
        "prev_omega": 0.5,
    }
    # Brak zamiaru przy niezerowej omega: thrust spada z zachowaniem MAX_DU_THRUST, yaw tłumi omega
    u_t, u_y = midle_lewel_control12(
        object_theta=1.0,
        object_omega=0.5,
        object_velocityXY=(0.0, 0.0),
        v_dir=(0.0, 0.0),
        distance_to_target=0.0,
        dt=dt,
        state=state,
    )
    max_du_thrust = 0.8 * dt
    max_du_yaw = 0.35 * dt
    assert u_t == 0.4 - max_du_thrust
    assert abs(u_y - 0.2) <= max_du_yaw + 1e-12
    assert state["mode"] == "idle"
    assert state["vel_side_filtered"] < 0.5
    assert state["prev_vel_err"] == 0.0

    # Ponowne pojawienie się zamiaru: brak skoku ponad rate-limit
    u_t2, u_y2 = midle_lewel_control12(
        object_theta=1.0,
        object_omega=0.4,
        object_velocityXY=(0.0, 0.0),
        v_dir=(1.0, 0.0),
        distance_to_target=5.0,
        dt=dt,
        state=state,
    )
    assert abs(u_t2 - u_t) <= max_du_thrust + 1e-12
    assert abs(u_y2 - u_y) <= max_du_yaw + 1e-12
