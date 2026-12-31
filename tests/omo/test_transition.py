"""Exercise the actual worker and measured-state IPC without a device."""
from contextlib import closing

import pytest
import yaml

import tests.omo.test_policy_warmup as fixture
from omo import _clock as time
from omo.real.keyboard import KeyboardSender
from omo.real.worker import open_policy
from tests.omo.conftest import profile_path
from tests.omo.test_policy_warmup import _step
from tests.omo.test_real_policy import _project_profile
from tests.omo.test_real_policy import project as project
from tests.omo.test_real_supervisor import arm
from tests.omo.test_real_supervisor import rig as rig

OPTIONS = [{'value': 0, 'label': 'short'}, {'value': 2, 'label': 'long'}]
SPEC = dict(default=0, options=OPTIONS, transition=dict(
    steps=3, max_step=.06, position_tolerance=.1, max_velocity=.1, max_angular_velocity=1., max_tilt_rad=.2,
    clips=[dict(value=i, frames=n, start={'joint0': 0., 'joint1': 0.}) for i, n in [(0, 3), (2, 8)]]))


def setup(project, rig):
    profile = profile_path(project)
    profile.write_text(yaml.safe_dump(dict(yaml.safe_load(profile.read_text()), real_motion=SPEC)))
    source = project / 'controller.py'
    text = source.read_text().replace('import Robot', 'import concat, Robot').replace(
        'physics_hz=200)', 'physics_hz=200, parameters=' + repr(dict(
            motion_id=dict(default=0, options=OPTIONS), motion_frame=dict(default=0, range=[0, 7]))) + ')')
    source.write_text(text.replace('constant([0.9, -1.4])',
                                   'concat([robot.commands("motion_id") * .06, robot.commands("motion_frame") * .01])'))
    _project_profile(project, rig)
    guard = arm(rig)
    guard.clock = time.monotonic
    return guard


def test_worker_switch_at_end_and_back(project, rig, monkeypatch):
    from dataclasses import replace
    state = fixture.STATE
    monkeypatch.setattr(fixture, "STATE", replace(state, imu=replace(state.imu, orientation=(1., 0., 0., 0.))))
    guard = setup(project, rig)
    with closing(KeyboardSender()) as pipe, open_policy(
            project, lambda: True, guard, keyboard_fd=pipe.reader.fileno(), start_motion=OPTIONS[0]) as link:
        def step(position=0.):
            frame = _step(link, guard, position)
            report = link.report(frame.sequence)
            return [t.q_des for _, t in frame.targets], report['motion_status']

        for i in range(4):
            assert step()[0] == pytest.approx([0, min(i, 2)*.01])
        assert pipe.motion(time.monotonic(), 1, 2, 4)
        assert step(.14)[1]['state'] == 'rejected'
        assert pipe.motion(time.monotonic(), 2, 2, 5)
        for i in range(1, 4):
            targets, status = step()
            assert targets[0] == pytest.approx(.04*i)
            assert status['state'] == ('active' if i == 3 else 'transition')
        assert status['effective_frame'] == 8 and status['motion_id'] == 2
        for i in range(1, 10):
            assert step()[0][1] == pytest.approx(min(i, 7)*.01)
        assert pipe.motion(time.monotonic(), 3, 0, 17)
        for _ in range(3):
            targets, status = step()
        assert targets == pytest.approx([0., 0.]) and status['effective_frame'] == 20


@pytest.mark.parametrize('fault', ['velocity', 'tilt', 'spin', 'missing', 'expired', 'frame', 'same'])
def test_reject_unsafe_or_stale_without_changing_reference(project, rig, fault):
    from dataclasses import replace

    from omo.real.transition import Transition
    from omo.replay import ReplayController

    setup(project, rig)
    with ReplayController(project, manifest=rig.guard.manifest) as replay:
        switch = Transition(SPEC, OPTIONS[0], replay.project, ['joint0', 'joint1'])
        switch.previous = {}
        switch.ready = True
        state = fixture.STATE
        imu = replace(state.imu, orientation=(1., 0., 0., 0.))
        if fault == 'missing':
            imu = None
        elif fault == 'tilt':
            imu = state.imu
        elif fault == 'spin':
            imu = replace(imu, angular_velocity=(2., 0., 0.))
        state = replace(state, imu=imu, joints=tuple(replace(j, position=0., velocity=1. if fault == 'velocity' else 0.)
                                                   for j in state.joints))
        request = (1. if fault == 'expired' else 2., 1, 0 if fault == 'same' else 2, 1 if fault == 'frame' else 19)
        assert switch.begin(state, 20, request, 2.) == dict(motion_id=0, motion_frame=0)
        assert switch.reason and switch.current == 0 and not switch.progress


def test_motion_pipe_disconnect_cancels_unconsumed_switch():
    from omo.real.keyboard import DriveKeys

    with closing(KeyboardSender()) as pipe:
        keys = DriveKeys(pipe.reader.fileno(), [])
        assert pipe.motion(time.monotonic(), 1, 2, 1)
        pipe.writer.close()
        previous = keys.install(time.monotonic())
        try:
            assert keys.motion is None
        finally:
            from botlab.command_input import restore_input_snapshot
            restore_input_snapshot(previous)


def test_out_of_envelope_during_transition_stops_policy(project, rig, monkeypatch):
    from dataclasses import replace

    state = fixture.STATE
    monkeypatch.setattr(fixture, 'STATE', replace(state, imu=replace(state.imu, orientation=(1., 0., 0., 0.))))
    guard = setup(project, rig)
    with closing(KeyboardSender()) as pipe, open_policy(
            project, lambda: True, guard, keyboard_fd=pipe.reader.fileno(), start_motion=OPTIONS[0]) as link:
        _step(link, guard, 0.)
        assert pipe.motion(time.monotonic(), 1, 2, 1)
        _step(link, guard, 0.)
        assert link.report(2)['motion_status']['state'] == 'transition'
        time.sleep(max(0., link.due - guard.clock()))
        link.request(guard, (replace(state, stamp=101.), None, (101., 101.), .001), guard.clock())
        deadline = guard.clock() + 2
        while not link.end and guard.clock() < deadline:
            assert link.poll(guard) is None
            time.sleep(.001)
        assert 'permitted pose' in link.end
        assert link.sequence == 2
