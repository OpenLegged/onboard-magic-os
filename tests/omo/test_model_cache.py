"""An immutable model can be reused, a mutable BotLab runtime cannot."""

from contextlib import closing
from unittest.mock import Mock

import pytest
from botlab._runtime import run as runtime

from omo._errors import OmoError
from omo.botlab_project import CompiledProject
from omo.model_cache import open_project, reuse_models
from tests.test_static_control_plan import deployed as deployed


def test_reopen_reuses_compile_but_not_model_buffers_session_or_parameters(deployed, monkeypatch):
    compile_model = Mock(wraps=runtime._load_model_with_transform)
    monkeypatch.setattr(runtime, "_load_model_with_transform", compile_model)
    folder = deployed.project_dir
    with reuse_models(folder):
        with closing(CompiledProject(folder)) as first:
            first._run.set_parameter("gain", 0.5)
            assert first._run.step().action.tolist() == [0.5]
            first.physics.model.body_mass[1] = 7
            first.physics.model.opt.timestep = 0.025
            first.physics.data.qpos[0] = 0.25
            first.physics.data.qvel[0] = 3

        with closing(CompiledProject(folder)) as second:
            assert first.physics.model is not second.physics.model
            assert first.physics.data is not second.physics.data
            assert first.session is not second.session
            assert second.physics.model.body_mass[1] == 1
            assert second.physics.model.opt.timestep == pytest.approx(0.005)
            assert second.physics.data.time == 0
            assert second.physics.data.qpos.tolist() == [0]
            assert second.physics.data.qvel.tolist() == [0]
            assert second._run.step().action.tolist() == [1.0]
            second.physics.model.body_mass[1] = 4
        with open_project(folder) as third:
            assert third.physics.model.body_mass[1] == 1
    compile_model.assert_called_once()

    # A different deployment may reuse the same directory and asset filenames.
    xml = folder / "assets/robot.xml"
    xml.write_text(xml.read_text().replace('mass="1"', 'mass="2"'))
    with reuse_models(folder), open_project(folder) as other:
        assert other.physics.model.body_mass[1] == 2
    assert compile_model.call_count == 2


def test_static_worker_never_falls_back_to_running_project_code(deployed, monkeypatch):
    folder = deployed.project_dir
    with reuse_models(folder):
        with open_project(folder):
            pass
        with pytest.raises(OmoError, match="switch"):
            open_project(folder.parent)
        (folder / "control-plan.json").unlink()
        with pytest.raises(OmoError, match="static"):
            open_project(folder)

    # Source and standalone users still get the normal SDK entry point.
    original = Mock()
    monkeypatch.setattr("botlab.open_headless", original)
    assert open_project(folder) is original.return_value
    original.assert_called_once_with(folder)


def test_reopen_restores_composed_spawn_poses_and_velocities(tmp_path):
    from botlab._control_plan import export_control_plan
    from botlab._project import load_project

    from tests.omo.test_robot_scope import NATIVE_GROUP_CONTROLLER, _project

    source = NATIVE_GROUP_CONTROLLER.replace('"spawnPosition":', '"initialQvel": [0.5], "spawnPosition":')
    folder = _project(tmp_path, source, {"botlab.identity.json": '{"id":"sample"}'})
    (folder / "control-plan.json").write_bytes(export_control_plan(load_project(folder)))

    with reuse_models(folder):
        with open_project(folder) as first:
            qpos, qvel = first.physics.data.qpos.tolist(), first.physics.data.qvel.tolist()
            assert qpos[8] == 1 and qvel[7] == 0.5
            first.step()
        with open_project(folder) as second:
            second.reset()
            assert second.physics.data.qpos.tolist() == qpos
            assert second.physics.data.qvel.tolist() == qvel
