"""The same provider policy applies inside both HIL and isolated real controllers."""

import json
from pathlib import Path
from unittest.mock import Mock

import pytest

from botlab._runtime._inference import controller_inference_info
from botlab._runtime._processors._model_session import OnnxSessionPool, shared_session_pool
from omo import manage
from omo._errors import OmoError
from omo.real.worker import open_policy
from tests.omo.test_real_policy import project as project
from tests.omo.test_real_supervisor import rig as rig
from tests.test_static_control_plan import deployed as deployed

ort = pytest.importorskip("onnxruntime")
CPU = "CPUExecutionProvider"
EXAMPLE = "ExampleExecutionProvider"
MODEL = Path(__file__).parents[1] / "assets" / "identity.onnx"


@pytest.fixture(autouse=True)
def clean_env(monkeypatch):
    monkeypatch.delenv("OMO_ORT_PROVIDER", raising=False)
    monkeypatch.delenv("OMO_ORT_THREADS", raising=False)


def test_auto_does_not_claim_a_provider_or_thread_count(monkeypatch):
    monkeypatch.setattr(ort, "get_available_providers", lambda: pytest.fail("probed ORT in gateway"))
    assert controller_inference_info() == {"provider": "auto"}
    assert manage._runtime_record()["inference"] == {"provider": "auto"}


@pytest.mark.parametrize("invalid", ["", "0", "65", "-1", "1.5", "auto"])
def test_invalid_threads_fail_at_service_startup(monkeypatch, invalid):
    monkeypatch.setenv("OMO_ORT_THREADS", invalid)
    with pytest.raises(OmoError, match="OMO_ORT_THREADS"):
        manage._runtime_record()


def test_provider_must_exist_at_startup_and_in_controller(monkeypatch):
    monkeypatch.setenv("OMO_ORT_PROVIDER", EXAMPLE)
    monkeypatch.setattr(ort, "get_available_providers", lambda: [CPU])
    with pytest.raises(OmoError, match=EXAMPLE):
        manage._runtime_record()
    with pytest.raises(ValueError, match=EXAMPLE):
        OnnxSessionPool().get("model", str(MODEL))


def test_explicit_provider_rejects_ort_startup_fallback(monkeypatch):
    monkeypatch.setenv("OMO_ORT_PROVIDER", EXAMPLE)
    monkeypatch.setattr(ort, "get_available_providers", lambda: [CPU, EXAMPLE])
    session = Mock()
    session.get_providers.return_value = [CPU]
    factory = Mock(return_value=session)
    monkeypatch.setattr(ort, "InferenceSession", factory)
    pool = OnnxSessionPool()
    with pytest.raises(RuntimeError, match="failed to initialize"):
        pool.get("model", str(MODEL))
    assert factory.call_args.kwargs["providers"] == [EXAMPLE]
    assert pool.session_info() == {}


def test_pool_uses_configured_threads_and_reports_actual_session_once(monkeypatch, capsys):
    monkeypatch.setenv("OMO_ORT_PROVIDER", CPU)
    monkeypatch.setenv("OMO_ORT_THREADS", "2")
    monkeypatch.setenv("OMO_ORT_SECRET", "not-a-setting")
    monkeypatch.setenv("BOTLAB_HIL_GATEWAY_TOKEN", "do-not-leak")
    env = manage._host_environment()
    assert env["OMO_ORT_PROVIDER"] == CPU and env["OMO_ORT_THREADS"] == "2"
    assert "OMO_ORT_SECRET" not in env and "BOTLAB_HIL_GATEWAY_TOKEN" not in env
    assert manage._runtime_record()["inference"] == {"provider": CPU, "intra_op_threads": 2}
    pool = OnnxSessionPool()
    session = pool.get("model", str(MODEL), requested="cuda")
    assert pool.get("model", str(MODEL)) is session
    assert pool.session_info() == {"model": {"providers": [CPU], "intra_op_threads": 2}}
    log = [line for line in capsys.readouterr().err.splitlines() if line.startswith("omo-inference: ")]
    assert len(log) == 1
    assert json.loads(log[0].removeprefix("omo-inference: ")) == pool.session_info()
    pool.clear()
    assert pool.session_info() == {}


def test_deployed_control_plan_reports_inference_on_its_normal_telemetry_path(deployed, monkeypatch):
    from contextlib import closing

    from omo.botlab_project import CompiledProject
    from omo.sim import SimAdapter

    monkeypatch.setenv("OMO_ORT_PROVIDER", CPU)
    monkeypatch.setenv("OMO_ORT_THREADS", "1")
    with closing(CompiledProject(deployed.project_dir)) as controller:
        controller.prepare()
        controller.reset()
        state = SimAdapter(controller.physics.model, controller.physics.data).snapshot()
        controller.compute(state, simulation=True)
        telemetry = controller.telemetry()
        assert telemetry["calls"] == 1 and telemetry["inference_ms"] > 0
        assert list(shared_session_pool().session_info().values()) == [
            {"providers": [CPU], "intra_op_threads": 1},
        ]
    assert shared_session_pool().session_info() == {}


def test_isolated_policy_reports_actual_provider_before_driving(project, rig, monkeypatch, capsys):
    monkeypatch.setenv("OMO_ORT_PROVIDER", CPU)
    monkeypatch.setenv("OMO_ORT_THREADS", "1")
    controller = project / "controller.py"
    source = controller.read_text().replace("import Robot", "import Robot, Model, concat")
    source = source.replace(
        "constant([0.9, -1.4])", 'concat([Model("identity.onnx")(robot.joint_position().at(0)), constant([0])])'
    )
    controller.write_text(source)
    (project / "identity.onnx").write_bytes(MODEL.read_bytes())
    with open_policy(project, lambda: True, rig.guard):
        line = capsys.readouterr().err.strip()
        report = json.loads(line.removeprefix("omo-inference: "))
        assert list(report.values()) == [{"providers": [CPU], "intra_op_threads": 1}]
