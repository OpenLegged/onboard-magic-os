"""The same provider policy applies inside both HIL and isolated real controllers."""

import json
import os
from pathlib import Path
from unittest.mock import Mock

import pytest
from botlab.inference import OnnxSessionPool, controller_inference_info, shared_session_pool

from omo import _cli, manage
from omo._errors import OmoError
from omo.real.worker import open_policy
from tests.omo.test_authority_lifecycle import deploy
from tests.omo.test_manage import Managed, a_host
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


def test_board_defaults_to_one_thread_without_changing_sdk_defaults(monkeypatch):
    monkeypatch.setattr(ort, "get_available_providers", lambda: pytest.fail("probed ORT in gateway"))
    assert controller_inference_info() == {"provider": "auto"}
    assert manage._runtime_record()["inference"] == {"provider": "auto", "intra_op_threads": 1}


@pytest.mark.parametrize("board", [None, 3])
def test_hil_resolves_each_run_without_leaking_project_settings(tmp_path, monkeypatch, board):
    if board is not None:
        monkeypatch.setenv("OMO_ORT_THREADS", str(board))
    script = ("import omo; from botlab.inference import OnnxSessionPool; "
              f"OnnxSessionPool().get('model', {str(MODEL.resolve())!r})")
    page = Managed(tmp_path, command=a_host(script))
    page.connect()
    try:
        for doc, requested in [({"inference": {"ort_threads": 2}}, 2), ({}, 1)]:
            expected = board or requested
            start = page.ask("start", **deploy(page, doc))
            assert start["ok"], start
            assert start["run"]["runtime"]["inference"]["intra_op_threads"] == expected
            run = page.hear("run.ended")["run"]
            assert run["ended"] == "finished", run
            assert run["runtime"] == start["run"]["runtime"]
            log = next(line for _, line in run["lines"] if line.startswith("omo-inference: "))
            assert json.loads(log.split(": ", 1)[1])["model"]["intra_op_threads"] == expected
            assert page.ask("status")["runtime"]["inference"]["intra_op_threads"] == (board or 1)
            assert os.getenv("OMO_ORT_THREADS") == (str(board) if board else None)
    finally:
        page.close()


@pytest.mark.parametrize("transport", ["ros", "wire"])
def test_standalone_host_uses_temporary_project_threads(tmp_path, monkeypatch, transport, capsys):
    config = tmp_path / "config"
    config.mkdir()
    (config / "sim2real.yaml").write_text("inference: {ort_threads: 2}")
    seen = []

    def host(args):
        seen.append(controller_inference_info()["intra_op_threads"])
        return 0

    monkeypatch.setattr(_cli, f"_cmd_{transport}_host", host)
    args = [transport, "host", str(tmp_path), "--seconds", "1"]
    if transport == "wire":
        args.extend(["--to", "127.0.0.1:12345"])
    assert _cli.main(args) == 0
    assert "OMO_ORT_THREADS" not in os.environ
    monkeypatch.setenv("OMO_ORT_THREADS", "4")
    assert _cli.main(args) == 0
    (config / "sim2real.yaml").write_text("inference: {ort_threads: false}")
    assert _cli.main(args) == 1
    assert "inference.ort_threads" in capsys.readouterr().err
    assert seen == [2, 4]
    assert os.environ["OMO_ORT_THREADS"] == "4"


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
    assert json.loads(log[0][len("omo-inference: "):]) == pool.session_info()
    pool.clear()
    assert pool.session_info() == {}


@pytest.mark.parametrize("provider, options, fallbacks, parsed_options, parsed_fallbacks", [
    ("TensorrtExecutionProvider", '{"trt_fp16_enable":true,"trt_engine_cache_enable":true}',
     "CUDAExecutionProvider,CPUExecutionProvider",
     {"trt_fp16_enable": True, "trt_engine_cache_enable": True}, ["CUDAExecutionProvider", CPU]),
    ("QNNExecutionProvider", '{"backend_path":"libQnnHtp.so"}', "CPUExecutionProvider",
     {"backend_path": "libQnnHtp.so"}, [CPU]),
])
def test_provider_options_and_fallbacks_reach_the_controller(
    monkeypatch, provider, options, fallbacks, parsed_options, parsed_fallbacks,
):
    monkeypatch.setenv("OMO_ORT_PROVIDER", provider)
    monkeypatch.setenv("OMO_ORT_PROVIDER_OPTIONS", options)
    monkeypatch.setenv("OMO_ORT_FALLBACK_PROVIDERS", fallbacks)
    monkeypatch.setenv("BOTLAB_HIL_GATEWAY_TOKEN", "do-not-leak")
    env = manage._host_environment()
    assert (env["OMO_ORT_PROVIDER"], env["OMO_ORT_PROVIDER_OPTIONS"], env["OMO_ORT_FALLBACK_PROVIDERS"]) == (
        provider, options, fallbacks)
    assert "BOTLAB_HIL_GATEWAY_TOKEN" not in env
    # The controller parses what the gateway passed: the contract's TensorRT and QNN examples.
    info = controller_inference_info(available=[provider, "CUDAExecutionProvider", CPU])
    assert info["provider"] == provider
    assert info["provider_options"] == parsed_options and info["fallback_providers"] == parsed_fallbacks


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


@pytest.mark.parametrize("threads", [1, 3])
def test_isolated_policy_reports_actual_provider_before_driving(project, rig, monkeypatch, capsys, threads):
    monkeypatch.setenv("OMO_ORT_PROVIDER", CPU)
    monkeypatch.setenv("OMO_ORT_THREADS", str(threads))
    controller = project / "controller.py"
    source = controller.read_text().replace("import Robot", "import Robot, Model, concat")
    source = source.replace(
        "constant([0.9, -1.4])", 'concat([Model("identity.onnx")(robot.joint_position().at(0)), constant([0])])'
    )
    controller.write_text(source)
    (project / "identity.onnx").write_bytes(MODEL.read_bytes())
    with open_policy(project, lambda: True, rig.guard):
        line = capsys.readouterr().err.strip()
        assert line.startswith("omo-inference: ")
        report = json.loads(line[len("omo-inference: "):])
        assert list(report.values()) == [{"providers": [CPU], "intra_op_threads": threads}]
