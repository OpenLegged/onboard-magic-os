"""The keeper preloads only immutable control plans and rejects stale candidates."""
import threading
from contextlib import closing, contextmanager
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from omo import _clock as time
from omo import control_loop, manage, standby
from tests.omo.test_archive_index import deploy
from tests.omo.test_manage import reference
from tests.omo.test_plan_contract import plan_archive as plan_archive
from tests.omo.test_plan_contract import upload

pytestmark = pytest.mark.skipif(not standby.SUPPORTED, reason="needs local descriptor passing")


@pytest.fixture
def service(tmp_path, monkeypatch):
    monkeypatch.setattr(control_loop, "ready", lambda: True)
    monkeypatch.setenv("PYTHONPATH", str(Path(manage.__file__).resolve().parents[2]))
    with closing(manage.Keeper(None, tmp_path / "store", channel=object(), preload=True)) as service:
        service._runs.mkdir(parents=True, exist_ok=True)
        yield service


def test_preload_never_executes_source_or_takes_ownership(service, monkeypatch):
    forbidden = Mock(side_effect=AssertionError("unexpected process or lifecycle"))
    monkeypatch.setattr(standby.subprocess, "Popen", forbidden)
    monkeypatch.setattr(manage.authority, "acquire", forbidden)
    key = deploy(service)
    service._load(dict(project_id=key[0], build_id=key[1]))
    worker = service._warm.worker
    worker.thread.join(3)
    assert worker.stopped.is_set() and not worker.ready.is_set()
    forbidden.assert_not_called()


@pytest.mark.parametrize("change", ["project", "runtime", "accelerator", "remove", "exit"])
def test_a_stale_or_removed_worker_is_discarded(service, plan_archive, monkeypatch, change):
    manifest, data = plan_archive()
    upload(service, manifest, data)
    request = reference(manifest)
    service._load(request)
    slot = service._warm
    worker = slot.worker
    assert worker.ready.wait(20)
    service._load(request)
    assert slot.take(worker.key, manage._host_environment) is worker
    if change == "remove":
        service._remove(request)
    elif change == "accelerator":
        monkeypatch.setattr(standby, "selected", lambda **kw: {"model": SimpleNamespace(
            folder=worker.folder / "new-accelerator", spec={"format": ".rknn"}, original_onnx=False)})
    elif change == "project":
        (worker.folder / "controller.py").write_bytes(b"edited")
    elif change == "runtime":
        monkeypatch.setenv("OMO_ORT_THREADS", "3")
    else:
        worker.process.kill()
        worker.process.wait(timeout=5)
    assert slot.take(worker.key, manage._host_environment) is None
    worker.thread.join(5)
    assert not worker.thread.is_alive() and not worker.folder.exists()
    assert worker.process.poll() is not None


def test_a_slow_load_can_be_cancelled_or_joined_without_restarting(service, plan_archive):
    manifest, data = plan_archive()
    upload(service, manifest, data)
    key = manifest["project"]["id"], manifest["build_id"]
    slot = service._warm
    gate = threading.Event()

    @contextmanager
    def prepare(key):
        assert gate.wait(5)
        with service._preload_project(key) as spec:
            yield spec

    slot.select(key, prepare)
    worker = slot.worker
    limit = time.monotonic() + 20
    assert slot.take(key, manage._host_environment, physical=True, deadline=limit) is None
    assert slot.take(key, manage._host_environment, deadline=limit, cancelled=lambda: True) is None
    assert not worker.stopped.is_set()
    release = threading.Timer(.35, gate.set)
    release.start()
    try:
        assert slot.take(key, manage._host_environment, deadline=limit) is worker
        assert worker.ready.is_set()
    finally:
        release.cancel()
        gate.set()
