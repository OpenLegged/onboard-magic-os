"""Build and validate a schema-1 ``omo-plugins.json`` catalog for BotLab Web.

Matches ``src/domain/hil/omoPluginCatalog.ts`` in BotLab:
- ``schema``: 1
- ``packages[]``: ``revision``, ``platform``, ``accelerator``, ``url``, ``sha256``, ``bytes``,
  and optional ``version``.
- Default ``url`` is a relative BOS key ``<revision>/<platform>/<accelerator>-<sha8>.tar``
  resolved against ``VITE_BOTLAB_BOS_BASE`` by BotLab Web.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import re
import tarfile
from pathlib import Path
from typing import Any
from urllib.parse import urlsplit

CATALOG_SCHEMA = 1
MAX_ARCHIVE = 512 * 1024 * 1024
_PLATFORM_RE = re.compile(r"^(x86_64|aarch64)-3\.\d+\.\d+-2\.\d+$")
_ACCELERATOR_RE = re.compile(r"^[a-z][a-z0-9_-]{0,31}$")
_SHA256_RE = re.compile(r"^[0-9a-f]{64}$")
_RELATIVE_KEY_RE = re.compile(r"^[A-Za-z0-9._-]+(?:/[A-Za-z0-9._-]+)*$")


def file_sha256(path: Path) -> str:
    hasher = hashlib.sha256()
    with path.open("rb") as src:
        for chunk in iter(lambda: src.read(1024 * 1024), b""):
            hasher.update(chunk)
    return hasher.hexdigest()


def _valid_package_url(value: str) -> bool:
    """The URL forms BotLab Web accepts: HTTPS, same-origin path, localhost HTTP or BOS key."""
    if not value or any(ch.isspace() for ch in value):
        return False
    if value.startswith("/") and not value.startswith("//"):
        return True
    try:
        parsed = urlsplit(value)
    except ValueError:
        return False
    if parsed.scheme == "https":
        return bool(parsed.netloc)
    if parsed.scheme == "http":
        host = (parsed.hostname or "").lower()
        return host in ("localhost", "127.0.0.1", "::1")
    return bool(
        _RELATIVE_KEY_RE.fullmatch(value)
        and not any(seg in (".", "..") for seg in value.split("/"))
    )


def read_upgrade_manifest(tar_path: Path) -> dict[str, Any]:
    with tarfile.open(tar_path, "r:") as archive:
        member = archive.getmember("omo-upgrade.json")
        if not member.isfile():
            raise ValueError(f"omo-upgrade.json in {tar_path} is not a regular file")
        raw = archive.extractfile(member)
        if raw is None:
            raise ValueError(f"Cannot read omo-upgrade.json from {tar_path}")
        return json.loads(raw.read().decode("utf-8"))


def make_entry(
    tar_path: Path,
    *,
    revision: str,
    platform: str,
    accelerator: str,
    version: str | None = None,
    url: str | None = None,
) -> dict[str, Any]:
    if not tar_path.is_file():
        raise ValueError(f"Package archive not found: {tar_path}")
    if not isinstance(revision, str):
        raise ValueError(f"Invalid revision: {revision!r}")
    rev = revision.strip()
    if not rev or len(rev) > 128:
        raise ValueError(f"Invalid revision: {revision!r}")
    if not isinstance(platform, str):
        raise ValueError(f"Invalid platform {platform!r}; expected machine-3.x.y-2.z")
    plat = platform.strip()
    if not _PLATFORM_RE.fullmatch(plat):
        raise ValueError(f"Invalid platform {platform!r}; expected machine-3.x.y-2.z")
    if not isinstance(accelerator, str):
        raise ValueError(f"Invalid accelerator id: {accelerator!r}")
    acc = accelerator.strip()
    if not _ACCELERATOR_RE.fullmatch(acc):
        raise ValueError(f"Invalid accelerator id: {accelerator!r}")
    if version is not None and not isinstance(version, str):
        raise ValueError(f"Invalid version: {version!r}")
    size = tar_path.stat().st_size
    if not 0 < size <= MAX_ARCHIVE:
        raise ValueError(f"Archive size {size} out of range (1..{MAX_ARCHIVE})")
    digest = file_sha256(tar_path)
    if url is None:
        object_url = f"{rev}/{plat}/{acc}-{digest[:8]}.tar"
    elif not isinstance(url, str):
        raise ValueError(f"Invalid package URL: {url!r}")
    else:
        object_url = url.strip()
    if not _valid_package_url(object_url):
        raise ValueError(f"Invalid relative BOS key or URL: {object_url!r}")
    entry: dict[str, Any] = {
        "revision": rev,
        "platform": plat,
        "accelerator": acc,
        "url": object_url,
        "sha256": digest,
        "bytes": size,
    }
    if version and version.strip():
        entry["version"] = version.strip()
    return entry


def validate_catalog(catalog: dict[str, Any]) -> dict[str, Any]:
    if (not isinstance(catalog, dict) or type(catalog.get("schema")) is not int
            or catalog.get("schema") != CATALOG_SCHEMA):
        raise ValueError("Invalid catalog: expected schema 1")
    packages = catalog.get("packages")
    if not isinstance(packages, list):
        raise ValueError("Invalid catalog: expected packages list")
    seen: set[tuple[str, str, str]] = set()
    normalized: list[dict[str, Any]] = []
    for index, pkg in enumerate(packages):
        if not isinstance(pkg, dict):
            raise ValueError(f"Invalid catalog entry at index {index}")
        fields: dict[str, str] = {}
        for field in ("revision", "platform", "accelerator", "url", "sha256"):
            value = pkg.get(field)
            if not isinstance(value, str) or not value.strip():
                raise ValueError(f"Missing or invalid {field!r} at index {index}")
            fields[field] = value.strip()
        if len(fields["revision"]) > 128:
            raise ValueError(f"Invalid revision {fields['revision']!r} at index {index}")
        if not _PLATFORM_RE.fullmatch(fields["platform"]):
            raise ValueError(f"Invalid platform {fields['platform']!r} at index {index}")
        if not _ACCELERATOR_RE.fullmatch(fields["accelerator"]):
            raise ValueError(f"Invalid accelerator {fields['accelerator']!r} at index {index}")
        if not _valid_package_url(fields["url"]):
            raise ValueError(f"Invalid package URL at index {index}")
        if not _SHA256_RE.fullmatch(fields["sha256"]):
            raise ValueError(f"Invalid sha256 at index {index}")
        size = pkg.get("bytes")
        if type(size) is not int or not 0 < size <= MAX_ARCHIVE:
            raise ValueError(f"Invalid bytes at index {index}")
        key = (fields["revision"], fields["platform"], fields["accelerator"])
        if key in seen:
            raise ValueError(f"Duplicate catalog entry for {key[2]} ({key[1]}) @ {key[0]}")
        seen.add(key)
        entry = {**fields, "bytes": size}
        version = pkg.get("version")
        if isinstance(version, str) and version.strip():
            entry["version"] = version.strip()
        normalized.append(entry)
    return {"schema": CATALOG_SCHEMA, "packages": normalized}


def build_catalog(entries: list[dict[str, Any]]) -> dict[str, Any]:
    return validate_catalog({"schema": CATALOG_SCHEMA, "packages": list(entries)})


def _parse_package_arg(spec: str) -> tuple[Path, str | None, str | None, str | None]:
    """Parse ``PATH`` or ``PATH::REVISION::PLATFORM::ACCELERATOR``."""
    parts = spec.split("::")
    if len(parts) == 1:
        return Path(parts[0]), None, None, None
    if len(parts) == 4:
        return Path(parts[0]), parts[1], parts[2], parts[3]
    raise argparse.ArgumentTypeError("Use TAR_PATH or TAR_PATH::REVISION::PLATFORM::ACCELERATOR")


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--tar",
        action="append",
        required=True,
        type=_parse_package_arg,
        metavar="SPEC",
        help="upgrade archive path (reads omo-upgrade.json), or PATH::REVISION::PLATFORM::ACCELERATOR",
    )
    parser.add_argument("--revision", help="default revision override when not embedded in SPEC")
    parser.add_argument("--platform", help="default platform (e.g. aarch64-3.10.12-2.35)")
    parser.add_argument("--accelerator", help="default accelerator id override")
    parser.add_argument("--version", dest="pkg_version", help="optional plugin version string")
    parser.add_argument("--out", type=Path, help="write JSON catalog to this file (stdout if omitted)")
    args = parser.parse_args(argv)

    entries: list[dict[str, Any]] = []
    for tar_path, rev, plat, acc in args.tar:
        manifest = read_upgrade_manifest(tar_path)
        npu = manifest.get("npu") if isinstance(manifest.get("npu"), dict) else {}
        revision = rev or args.revision or manifest.get("revision") or ""
        platform = plat or args.platform or ""
        accelerator = acc or args.accelerator or npu.get("accelerator") or "rknn"
        version = args.pkg_version or (npu.get("version") if isinstance(npu.get("version"), str) else None)
        entries.append(
            make_entry(
                tar_path,
                revision=revision,
                platform=platform,
                accelerator=accelerator,
                version=version,
            )
        )

    payload = json.dumps(build_catalog(entries), indent=2, sort_keys=False) + "\n"
    if args.out is not None:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        staged = args.out.with_name(args.out.name + ".part")
        try:
            staged.write_text(payload, encoding="utf-8")
            os.replace(staged, args.out)
        finally:
            staged.unlink(missing_ok=True)
    else:
        print(payload, end="")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
