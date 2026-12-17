"""Local HIL HTTP boundary: bootstrap, origin isolation, and request limits."""
import json
import threading
from urllib.error import HTTPError
from urllib.request import Request, urlopen

import pytest

from botlab._server import start_project_server


class Host:
    def handle(self, method, path, body=None):
        return {"selectedTarget": "x5", "method": method, "path": path, "body": body}


@pytest.fixture
def server(tmp_path):
    (tmp_path / "index.html").write_text("<html><head></head><body>editor</body></html>")
    httpd, base = start_project_server(tmp_path, "127.0.0.1", 0,
                                      ui_dir=tmp_path, hil=Host())
    thread = threading.Thread(target=httpd.serve_forever, daemon=True)
    thread.start()
    try:
        yield httpd, base
    finally:
        httpd.shutdown()
        httpd.server_close()
        thread.join()


def test_bootstrap_and_authorized_state(server):
    httpd, base = server
    with urlopen(base) as response:
        source = response.read().decode()
        assert "window.BOTLAB_HIL=" in source
        assert httpd.botlab_hil_token in source
        assert response.headers["Cache-Control"] == "no-store"
    request = Request(base + "/hil/state", headers={"X-Botlab-Hil-Token": httpd.botlab_hil_token})
    with urlopen(request) as response:
        assert json.load(response)["selectedTarget"] == "x5"


@pytest.mark.parametrize("override", [{}, {"Origin": "https://other.example"}, {"Host": "other.example"}])
def test_rejects_untrusted_calls(server, override):
    httpd, base = server
    headers = {"Content-Type": "application/json"}
    if override:
        headers["X-Botlab-Hil-Token"] = httpd.botlab_hil_token
    headers.update(override)
    with pytest.raises(HTTPError) as error:
        urlopen(Request(base + "/hil/start", data=b"{}", headers=headers))
    assert error.value.code == 403


def test_rejects_oversized_body_before_read(server):
    httpd, base = server
    headers = {"Content-Type": "application/json", "X-Botlab-Hil-Token": httpd.botlab_hil_token,
               "Content-Length": str(49 * 1024 * 1024)}
    with pytest.raises(HTTPError) as error:
        urlopen(Request(base + "/hil/models", data=b"{}", headers=headers), timeout=2)
    assert error.value.code == 400


def test_valid_post_and_stale_token(server):
    httpd, base = server
    headers = {"Content-Type": "application/json", "X-Botlab-Hil-Token": httpd.botlab_hil_token,
               "Origin": base}
    with urlopen(Request(base + "/hil/start", data=b"{}", headers=headers)) as response:
        assert json.load(response)["body"] == {}
    headers["X-Botlab-Hil-Token"] = "old-token"
    with pytest.raises(HTTPError) as error:
        urlopen(Request(base + "/hil/start", data=b"{}", headers=headers))
    assert error.value.code == 403


@pytest.mark.parametrize("argv", [["run", "--hil", "x5"], ["agent", "connect"],
                                  ["target", "list"], ["deploy", "--target", "cpu"]])
def test_local_cli_never_starts_an_independent_inference_service(argv):
    from botlab._cli import main

    with pytest.raises(SystemExit) as error:
        main(argv)
    assert error.value.code == 2


def test_editor_does_not_bootstrap_a_model_target(project_dir, tmp_path, monkeypatch):
    from botlab import _cli

    monkeypatch.setattr(_cli, "ensure_browser_runtime", lambda: tmp_path)
    (tmp_path / "index.html").write_text("<html><head></head><body>editor</body></html>")
    calls = []

    def serve(folder, host, port, *, ui_dir, open_browser):
        httpd, base = start_project_server(folder, host, port, ui_dir=ui_dir)
        with httpd:
            thread = threading.Thread(target=httpd.serve_forever, daemon=True)
            thread.start()
            try:
                with urlopen(base, timeout=3) as response:
                    assert b"window.BOTLAB_HIL" not in response.read()
                for request, status in [
                    (Request(base, headers={"Host": "different.example"}), 403),
                    (Request(base + "/hil/start", data=b"{}"), 404),
                ]:
                    with pytest.raises(HTTPError) as error:
                        urlopen(request, timeout=3)
                    assert error.value.code == status
                calls.append(host)
            finally:
                httpd.shutdown()
                thread.join()

    monkeypatch.setattr(_cli, "serve_project", serve)
    assert _cli.main(["run", str(project_dir)]) == 0
    assert calls == ["127.0.0.1"]
