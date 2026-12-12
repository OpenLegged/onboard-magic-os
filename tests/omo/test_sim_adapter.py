"""The MuJoCo adapter: the only writer of the actuator entry, the PD
evaluated once per substep, and nothing executed without passing the gate."""
import pytest

from omo._errors import AdapterError
from omo.contract import EFFORT, InputStatus, JointLimits, Range
from omo.sim import ACTIVE, FAULT, IDLE, STOPPED, Actuation, ImuSensors, SimAdapter
from tests.omo.conftest import control, pd, stop

mujoco = pytest.importorskip("mujoco")

MOTORS = '<motor joint="joint0" ctrlrange="-5 5"/><motor joint="joint1"/>'
SENSORS = """<sensor>
    <gyro name="gyro" site="imu"/>
    <accelerometer name="accel" site="imu"/>
    <framequat name="quat" objtype="body" objname="upper"/>
  </sensor>"""
# A fixed two-joint arm under gravity. Only the first joint has limits, so
# the tests can tell a declared limit from an undeclared one.
ARM = """<mujoco>
  <compiler angle="radian"/>
  <option gravity="0 0 -9.81"/>
  <worldbody><body name="root" pos="0 0 1">
    <geom type="sphere" size="0.05" mass="1"/>
    <body name="upper" pos="0 0 -0.2"><joint name="joint0" axis="0 1 0" range="-1 1" limited="true"/>
      <geom type="capsule" fromto="0 0 0 0 0 -0.2" size="0.02" mass="1"/>
      <site name="imu" pos="0 0 -0.1"/>
      <body pos="0 0 -0.2"><joint name="joint1" axis="1 0 0"/>
        <geom type="capsule" fromto="0 0 0 0 0 -0.2" size="0.02" mass="1"/>
        <body pos="0 0 -0.2"><joint name="tip" axis="0 1 0"/>
          <geom type="capsule" fromto="0 0 0 0 0 -0.2" size="0.02" mass="1"/>
        </body>
      </body>
    </body>
  </body></worldbody>
  <actuator>{actuators}</actuator>
  {sensors}
</mujoco>"""


def arm(actuators=MOTORS, sensors="") -> str:
    return ARM.format(actuators=actuators, sensors=sensors)


def build(xml=None, *, timestep=None, **options) -> SimAdapter:
    model = mujoco.MjModel.from_xml_string(xml if xml is not None else arm())
    if timestep is not None:
        model.opt.timestep = timestep
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    return SimAdapter(model, data, mujoco=mujoco, **options)


HOLD = (("joint0", pd(q_des=0.3)), ("joint1", pd(q_des=-0.2, kp=20.0, kd=0.8)))


def test_it_reads_the_commanded_joints_and_the_limits_the_model_declares():
    adapter = build()
    assert adapter.joints == ("joint0", "joint1")  # the unactuated tip is not commanded
    assert adapter.limits == {
        "joint0": JointLimits(position=Range(-1.0, 1.0), effort=Range(-5.0, 5.0)),
        "joint1": JointLimits(),
    }
    assert (adapter.joint_of(0), adapter.joint_of(1), adapter.joint_of(7)) == (
        "joint0", "joint1", None,
    )
    assert adapter.actuation["joint1"] == Actuation(1, 1, 1)
    assert (adapter.target_id, adapter.generation, adapter.status, adapter.time) == (
        "sim", 1, IDLE, 0.0,
    )


def test_pd_runs_once_per_substep_on_the_current_state():
    adapter = build(decimation=4)
    model, data = adapter.model, adapter.data
    # The same physics stepped by hand: evaluate on the state, write, step.
    reference = mujoco.MjData(model)
    mujoco.mj_forward(model, reference)
    applied = []
    for _ in range(4):
        applied.append((
            10.0 * (0.3 - reference.qpos[0]) - 0.5 * reference.qvel[0],
            20.0 * (-0.2 - reference.qpos[1]) - 0.8 * reference.qvel[1],
        ))
        reference.ctrl[0], reference.ctrl[1] = applied[-1]
        mujoco.mj_step(model, reference)

    assert adapter.command(control(targets=HOLD)).accepted
    report = adapter.advance()

    assert (report.sequence, report.stamp, report.status) == (
        1, pytest.approx(4 * model.opt.timestep), ACTIVE,
    )
    assert data.ctrl.tolist() == reference.ctrl.tolist()
    assert data.ctrl.tolist() == pytest.approx(list(applied[-1]))
    assert data.qpos.tolist() == reference.qpos.tolist()
    assert data.qvel.tolist() == reference.qvel.tolist()
    # The torque followed the state inside the period: it is not the first
    # evaluation held for four substeps.
    assert applied[-1] != pytest.approx(applied[0])


def test_effort_mode_writes_the_torque_as_it_is():
    adapter = build()
    assert adapter.command(control(mode=EFFORT)).accepted
    adapter.advance()
    assert adapter.data.ctrl.tolist() == [0.7, -1.2]


def test_a_command_is_executed_until_its_expiry_and_no_longer():
    adapter = build(timestep=1.0 / 512)
    lifetime = 8.0 / 512
    assert adapter.command(control(expires_at=lifetime, targets=HOLD)).accepted
    for _ in range(8):
        adapter.advance()
    assert adapter.status == ACTIVE
    assert adapter.data.ctrl.tolist() != [0.0, 0.0]
    report = adapter.advance()
    assert (report.status, report.reason) == (STOPPED, f"command 1 expired at {lifetime:g} s")
    assert adapter.data.ctrl.tolist() == [0.0, 0.0]


def test_a_resend_does_not_extend_a_command():
    adapter = build(timestep=1.0 / 512)
    assert adapter.command(control(expires_at=4.0 / 512, targets=HOLD)).accepted
    for _ in range(3):
        adapter.advance()
    again = adapter.command(control(sequence=1, expires_at=1.0, targets=HOLD))
    assert (again.accepted, again.sequence, again.stamp) == (False, 1, 3.0 / 512)
    assert again.reason == (
        "old sequence 1: the last applied is 1; a resend does not extend a command"
    )
    for _ in range(2):
        report = adapter.advance()
    assert report.status == STOPPED
    assert report.reason == "command 1 expired at 0.0078125 s"


def test_a_refused_frame_changes_nothing():
    adapter = build()
    assert adapter.command(control(targets=HOLD)).accepted
    refused = adapter.command(control(session="s2"))
    assert (refused.accepted, refused.sequence, refused.stamp) == (False, 1, 0.0)
    assert "session mismatch" in refused.reason
    assert (adapter.session, adapter.status) == ("s1", ACTIVE)
    adapter.advance()
    assert adapter.data.ctrl.tolist() == pytest.approx([3.0, -4.0])
    broken = adapter.command("stop")
    assert (broken.accepted, broken.sequence, broken.reason) == (
        False, None, "frame: not a CommandFrame",
    )


def test_a_stop_frame_ends_the_command_and_the_session_may_resume():
    adapter = build()
    adapter.command(control())
    adapter.advance()
    assert adapter.command(stop(sequence=0)).accepted
    report = adapter.advance()
    assert (report.status, report.reason) == (STOPPED, "stop command 0")
    assert adapter.data.ctrl.tolist() == [0.0, 0.0]
    assert adapter.session == "s1"
    assert adapter.command(control(sequence=2)).accepted
    assert adapter.status == ACTIVE


def test_control_passes_only_through_release_or_a_new_generation():
    adapter = build()
    adapter.command(control(sequence=1))
    assert "session mismatch" in adapter.command(control(sequence=2, session="s2")).reason

    adapter.release()
    assert (adapter.session, adapter.status, adapter.reason) == (
        None, STOPPED, "control released",
    )
    assert adapter.command(control(sequence=1, session="s2")).accepted

    assert adapter.reset() == 2
    assert (adapter.session, adapter.status) == (None, IDLE)
    stale = adapter.command(control(sequence=9, session="s2"))
    assert stale.reason == "stale generation: the frame is from generation 1, the adapter is on 2"
    assert adapter.command(control(sequence=1, session="s3", generation=2)).accepted


def test_state_reports_the_commanded_joints_on_the_adapter_clock():
    adapter = build()
    state = adapter.state()
    assert (state.target_id, state.generation, state.sequence, state.stamp) == ("sim", 1, 0, 0.0)
    assert [item.name for item in state.joints] == ["joint0", "joint1"]
    assert [(item.position, item.velocity, item.effort) for item in state.joints] == [
        (0.0, 0.0, 0.0),
    ] * 2
    assert state.inputs == (InputStatus("joint_state", True),)
    assert state.imu is None

    adapter.command(control(mode=EFFORT))
    adapter.advance()
    state = adapter.state()
    assert (state.sequence, state.stamp) == (1, pytest.approx(0.002))
    assert [item.effort for item in state.joints] == [0.7, -1.2]


def test_an_imu_is_read_from_named_sensors_and_matches_the_state():
    adapter = build(
        arm(sensors=SENSORS),
        imu=ImuSensors(gyro="gyro", accelerometer="accel", orientation="quat"),
    )
    state = adapter.state()
    assert state.inputs == (InputStatus("joint_state", True), InputStatus("imu", True))
    assert state.imu.orientation == pytest.approx((1.0, 0.0, 0.0, 0.0))
    assert state.imu.linear_acceleration == pytest.approx((0.0, 0.0, 9.81), abs=1e-6)

    adapter.command(control(targets=HOLD))
    for _ in range(25):
        adapter.advance()
    state = adapter.state()
    model, data = adapter.model, adapter.data
    fresh = mujoco.MjData(model)
    fresh.qpos[:] = data.qpos
    fresh.qvel[:] = data.qvel
    mujoco.mj_forward(model, fresh)
    assert state.imu.orientation != pytest.approx((1.0, 0.0, 0.0, 0.0))
    assert state.imu.orientation == pytest.approx(tuple(fresh.sensordata[6:10]))
    assert state.imu.angular_velocity == pytest.approx(tuple(fresh.sensordata[0:3]))


def test_an_imu_that_cannot_be_read_refuses_the_adapter():
    with pytest.raises(AdapterError, match="IMU sensor 'nope': not in the model"):
        build(imu=ImuSensors(gyro="nope", accelerometer="accel"))
    with pytest.raises(AdapterError, match="IMU sensor 'accel': not a gyro sensor"):
        build(arm(sensors=SENSORS), imu=ImuSensors(gyro="accel", accelerometer="gyro"))


@pytest.mark.parametrize(("actuators", "problem"), [
    ('<motor joint="joint0"/><motor joint="joint0"/>',
     "joint 'joint0': driven by actuators 0 and 1; OMO needs one actuator per joint"),
    ("", "the model has no joint actuator; nothing to control"),
])
def test_only_one_actuator_per_joint_is_accepted(actuators, problem):
    with pytest.raises(AdapterError, match=problem):
        build(arm(actuators))


def test_a_joint_with_several_axes_is_refused():
    ball = arm('<motor joint="ball"/>').replace(
        '<joint name="joint0" axis="0 1 0" range="-1 1" limited="true"/>',
        '<joint name="ball" type="ball"/>',
    )
    with pytest.raises(AdapterError, match="joint 'ball': not a hinge or slide joint"):
        build(ball)


def test_the_models_own_limits_guard_the_gate():
    adapter = build()
    wide = control(targets=(("joint0", pd(tau_min=-6.0, tau_max=6.0)), ("joint1", pd())))
    assert adapter.command(wide).reason == (
        "joint 'joint0': the torque range [-6, 6] is wider than the effort range [-5, 5]"
    )
    far = control(targets=(("joint0", pd(q_des=1.5, tau_min=-5.0, tau_max=5.0)), ("joint1", pd())))
    assert adapter.command(far).reason == "joint 'joint0': q_des 1.5 is outside [-1, 1]"
    # A refused sequence is not consumed.
    inside = control(targets=(("joint0", pd(tau_min=-5.0, tau_max=5.0)), ("joint1", pd())))
    assert adapter.command(inside).accepted


def test_a_torque_that_is_not_finite_turns_the_motors_off():
    adapter = build()
    adapter.command(control(targets=HOLD))
    adapter.data.qpos[0] = float("nan")
    report = adapter.advance()
    assert (report.status, report.reason) == (
        FAULT, "joint 'joint0': torque is not finite; motors are off",
    )
    assert adapter.data.ctrl.tolist() == [0.0, 0.0]


def test_the_decimation_must_be_a_positive_integer():
    with pytest.raises(AdapterError, match="decimation must be a positive integer, not 0"):
        build(decimation=0)


@pytest.mark.parametrize("drive", [
    '<position joint="joint0" kp="0.55" ctrlrange="-10 10" forcerange="-0.96 0.96"/>',
    '<velocity joint="joint0" kv="0.85"/>',
    '<motor joint="joint0" gear="2"/>',
    '<general joint="joint0" dyntype="filter" dynprm="0.05" gainprm="2"/>',
])
def test_raw_ctrl_matches_mujoco_in_a_mixed_model_and_expires_without_driving(drive):
    from omo import transport
    from omo.contract import MUJOCO_CTRL, MujocoCtrl

    adapter = build(arm(drive + '<motor joint="joint1"/>', SENSORS), decimation=4,
                    imu=ImuSensors(gyro="gyro", accelerometer="accel", orientation="quat"))
    assert adapter.modes == (MUJOCO_CTRL,)
    assert not adapter.command(control()).accepted
    assert not adapter.command(control(mode=EFFORT)).accepted
    # Legal servo inputs can exceed the joint's angle and output force limits.
    frame = control(mode=MUJOCO_CTRL, expires_at=adapter.timestep * 4,
                    targets=(("joint1", MujocoCtrl(-0.2)), ("joint0", MujocoCtrl(1.5))))
    carried = transport.decode_frame(transport.encode_frame(frame))
    assert carried == frame and adapter.command(carried).accepted
    reference = mujoco.MjData(adapter.model)
    reference.ctrl[:] = [1.5, -0.2]
    for _ in range(4):
        mujoco.mj_step(adapter.model, reference)
    assert adapter.advance().status == ACTIVE
    assert adapter.data.qpos.tolist() == pytest.approx(reference.qpos)
    assert adapter.data.qvel.tolist() == pytest.approx(reference.qvel)
    state = adapter.snapshot()
    assert state.sim_data["ctrl"] == (1.5, -0.2)
    assert state.joints[0].effort == pytest.approx(reference.qfrc_actuator[0])
    flags = adapter.model.opt.disableflags
    assert adapter.advance().status == STOPPED
    assert adapter.model.opt.disableflags == flags
    assert all(j.effort == 0 for j in adapter.state().joints)
    assert not build().command(frame).accepted
