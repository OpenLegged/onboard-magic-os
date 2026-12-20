"""The one botlab-python build OMO is built against.

``botlab`` is not OMO's code: the SDK, the native runtime and the HIL agent
and gateway all come from ``botlab-python``. OMO depends on a single tag of it
(``pyproject.toml`` names it; ``REQUIREMENT`` below repeats it and a test keeps
the two equal). The tag is the name people read; ``BOTLAB_COMMIT`` is the
commit it named when OMO pinned it, the same commit ``uv.lock`` holds. A bp
version number alone does not identify a build: bp kept ``0.4.1`` while its
branch moved, and a wheel built from a git commit carries no commit id at all.
So the pin is also a digest of the packaged sources, and :func:`verify` checks
an installed ``botlab`` against it.
"""
from __future__ import annotations

import hashlib
import json
from importlib import metadata
from pathlib import Path

from ._errors import OmoError

#: The repository the dependency is fetched from, the exact tag pinned and the
#: commit that tag named when it was pinned.
BOTLAB_URL = "https://github.com/OpenLegged/botlab-python"
BOTLAB_TAG = "dev-20261220"
BOTLAB_COMMIT = "0a625699037a2b04e48f2b4b9da35c9a3a2959f2"
#: ``botlab.__version__`` of that commit. It is also the version the BotLab
#: browser runtime release must match; see docs/install-release.md.
BOTLAB_VERSION = "0.5.0"
#: SHA-256 over the packaged ``botlab`` sources of that commit (every ``.py``
#: and ``py.typed`` under ``src/botlab``): sorted path, NUL, content digest.
BOTLAB_SOURCE_SHA256 = "99499c964b20b8f2f5104fcf2b99754ca2e576e45bbb8ee5c7721e6f0db5009f"

#: The dependency as OMO's metadata declares it.
REQUIREMENT = f"botlab-python @ git+{BOTLAB_URL}@{BOTLAB_TAG}"


class BotlabMismatch(OmoError):
    """The installed botlab-python is not the build OMO was pinned to."""


def source_sha256(root: Path) -> str:
    """Digest of the ``botlab`` package under ``root``: what a wheel built from
    the pinned commit installs, docs and bytecode caches aside."""
    root = Path(root)
    digest = hashlib.sha256()
    for path in sorted(root.rglob("*")):
        if (not path.is_file() or "__pycache__" in path.parts
                or path.suffix not in (".py", ".typed")):
            continue
        content = hashlib.sha256(path.read_bytes()).hexdigest()
        digest.update(f"{path.relative_to(root).as_posix()}\0{content}\n".encode())
    return digest.hexdigest()


def installed() -> dict:
    """What is installed as ``botlab``: its version, the commit it was fetched
    from (``None`` for a wheel or an archive) and its source digest."""
    import botlab

    dist = metadata.distribution("botlab-python")
    direct = json.loads(dist.read_text("direct_url.json") or "{}")
    root = Path(botlab.__file__).resolve().parent
    return {
        "version": dist.version,
        "commit": direct.get("vcs_info", {}).get("commit_id"),
        "source_sha256": source_sha256(root),
        "package": str(root),
    }


def verify() -> dict:
    """Check the installed ``botlab`` against the pin; say every way it differs."""
    found = installed()
    problems = []
    if found["version"] != BOTLAB_VERSION:
        problems.append(f"version {found['version']} is not {BOTLAB_VERSION}")
    if found["commit"] is not None and found["commit"] != BOTLAB_COMMIT:
        problems.append(f"commit {found['commit']} is not {BOTLAB_COMMIT}")
    if found["source_sha256"] != BOTLAB_SOURCE_SHA256:
        problems.append(f"sources {found['source_sha256']} are not {BOTLAB_SOURCE_SHA256}")
    if problems:
        raise BotlabMismatch(
            "botlab-python at " + found["package"] + " is not the pinned build: " + "; ".join(problems)
        )
    return found
