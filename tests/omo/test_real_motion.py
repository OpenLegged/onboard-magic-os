import pytest

from omo._errors import ManifestError
from omo.botlab_project import ProjectNotSupported
from omo.real.motion import apply, choices, select
from omo.replay import ReplayController
from tests.omo.conftest import write_arm_project
from tests.omo.test_replay import controller, measured

OPTIONS = [{"label": "short", "value": 0}, {"label": "long", "value": 2}]
DOC = {"real_motion": {"default": 0, "options": OPTIONS}}


@pytest.mark.parametrize("value", [True, False, 1, 2., None, "2", -1, {}, []])
def test_refuse_unknown_motion(value):
    with pytest.raises(ManifestError):
        select(DOC, {"motion_id": value})


def test_selection_must_be_explicit():
    assert select({}, {}) is None
    assert select(DOC, {}) == OPTIONS[0]
    with pytest.raises(ManifestError):
        select(DOC, {"calibration": {}, "motion_id": 0})
    with pytest.raises(ManifestError):
        choices({"real_motion": {"default": 0, "options": OPTIONS * 2}})
    with pytest.raises(ManifestError):
        select({}, {"motion_id": 0})


@pytest.mark.parametrize("request_fields,expected", [({}, 0), ({"motion_id": 2}, 2)])
def test_selection_controls_first_measured_frame(tmp_path, request_fields, expected):
    source = controller('concat([robot.commands("motion_id"), constant([-0.25])])', raw=True)
    source = source.replace('physics_hz=200)', '''physics_hz=200, parameters={{
        "motion_id": {{"default": 0, "options": [{{"label":"short","value":0}}, {{"label":"long","value":2}}]}}
    }})''')
    with ReplayController(write_arm_project(tmp_path / "arm", controller=source)) as replay:
        invalid = {"real_motion": {"default": 0, "options": [OPTIONS[0], {"label": "other", "value": 2}]}}
        with pytest.raises(ProjectNotSupported):
            apply(replay.project, invalid, select(invalid, {}))
        apply(replay.project, DOC, select(DOC, request_fields))
        frame = replay.compute(measured(replay))
        assert [target.tau for _, target in frame.targets] == [expected, -0.25]
        with pytest.raises(ProjectNotSupported):
            apply(replay.project, DOC, OPTIONS[0])
