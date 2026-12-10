"""Every schema field is required, an unverified value is explicit, and nothing is defaulted."""
import re

import pytest
import yaml

from omo.adapter.manifest import (
    ADAPTER_INTERFACE_VERSION,
    SCHEMA,
    ManifestError,
    load_manifest,
    validate_manifest,
)
from tests.omo.conftest import Q1, TEMPLATE, complete_document, remove_field, set_field

# Cleared for the public repository by the user on 2026-12-10: the stop and
# start commands of the two other writers. Anything else vendor-specific fails
# the Q1 test below.
Q1_WRITERS = [
    {
        "id": "onboard_runtime",
        "active_if": ["systemctl", "is-active", "--quiet", "q1-sim2real-runtime.service"],
        "stop": ["sudo", "systemctl", "stop", "q1-sim2real-runtime.service"],
        "start": ["sudo", "systemctl", "start", "q1-sim2real-runtime.service"],
    },
    {
        "id": "vendor_motion_control",
        "active_if": None,
        "stop": ["aima", "em", "stop-app", "mc"],
        "start": ["aima", "em", "start-app", "mc"],
    },
]


def schema_paths(schema, path=""):
    """Every path a manifest made only of nulls reports as pending."""
    if isinstance(schema, dict):
        return {leaf for key, sub in schema.items()
                for leaf in schema_paths(sub, f"{path}.{key}" if path else key)}
    return {path}


def test_template_lists_every_schema_field_and_no_value():
    manifest = load_manifest(TEMPLATE)
    assert set(manifest.pending) == schema_paths(SCHEMA)
    assert {path.split(".")[0] for path in manifest.pending} == set(SCHEMA)
    assert not manifest.ready
    assert manifest.ownership is None


def test_complete_manifest_is_ready_and_types_its_ownership():
    manifest = validate_manifest(complete_document())
    assert manifest.pending == ()
    assert manifest.ready
    assert manifest.id == "example"
    ownership = manifest.ownership
    assert ownership.acquire.probe == ("count",)
    assert ownership.acquire.settle_timeout_s == 5.0
    assert ownership.release.timeout_s == 10.0
    assert [item.id for item in ownership.writers] == ["vendor_controller", "policy_runtime"]
    assert ownership.writers[0].stop == ("stop", "vendor_controller")
    assert ownership.writers[1].start == ("start", "policy_runtime")


@pytest.mark.parametrize("path", [
    "adapter.id", "robot.model_asset", "io.joint_command", "ownership.acquire.probe",
    "ownership.vendor_writers", "calibration_schema",
])
def test_removed_field_is_an_error_not_pending(path):
    document = complete_document()
    remove_field(document, path)
    with pytest.raises(ManifestError, match=re.escape(f"{path}: missing")):
        validate_manifest(document)


def test_null_is_pending_and_withholds_the_typed_ownership():
    document = complete_document()
    set_field(document, "ownership.command_timeout_s", None)
    manifest = validate_manifest(document)
    assert manifest.pending == ("ownership.command_timeout_s",)
    assert not manifest.ready
    assert manifest.ownership is None


@pytest.mark.parametrize("path", [
    "io.joint_command.topic", "behaviors.stop.gains", "selfcheck[0].check",
])
def test_null_inside_a_free_form_value_is_pending(path):
    document = complete_document()
    set_field(document, path, None)
    assert path in validate_manifest(document).pending


def test_a_vendor_name_that_is_not_verified_is_pending():
    document = complete_document()
    set_field(document, "joints.vendor_map.hip", None)
    assert validate_manifest(document).pending == ("joints.vendor_map.hip",)


@pytest.mark.parametrize(("path", "value", "problem"), [
    ("adapter.id", "Example", "must use lower-case"),
    ("adapter.id", "", "must be a non-empty string"),
    ("adapter.interface_version", True, "must be an integer"),
    ("capabilities.command_modes", "position_pd", "must be a list of non-empty strings"),
    ("limits.position", [1, 2], "must be a mapping"),
    ("ownership.command_timeout_s", 0, "must be a positive number"),
    ("ownership.command_timeout_s", float("inf"), "must be a positive number"),
    ("ownership.acquire.probe", [], "must be a non-empty command"),
    ("ownership.vendor_writers", {"id": "x"}, "must be a list"),
    ("ownership.vendor_writers[0].stop", [], "must be a non-empty command"),
    ("selfcheck", "versions", "must be a list"),
])
def test_wrong_shape_is_an_error(path, value, problem):
    document = complete_document()
    set_field(document, path, value)
    with pytest.raises(ManifestError, match=re.escape(f"{path}: {problem}")):
        validate_manifest(document)


def test_unknown_field_is_an_error():
    document = complete_document()
    document["adapter"]["nickname"] = "dex"
    with pytest.raises(ManifestError, match="adapter: unknown field 'nickname'"):
        validate_manifest(document)


@pytest.mark.parametrize(("change", "message"), [
    (lambda d: set_field(d, "adapter.interface_version", 2), "2 is not supported by this runtime"),
    (lambda d: set_field(d, "capabilities.command_modes", ["torque"]), "unknown command mode 'torque'"),
    (lambda d: set_field(d, "capabilities.command_modes", []), "must name at least one mode"),
    (lambda d: set_field(d, "joints.canonical_order", ["hip", "hip"]), "must not repeat a joint"),
    (lambda d: set_field(d, "joints.vendor_map", {"hip": "Hip"}), "joint without a vendor name 'knee'"),
    (lambda d: set_field(d, "joints.vendor_map", {"hip": "Hip", "knee": "Knee", "toe": "Toe"}),
     "vendor name of an unknown joint 'toe'"),
    (lambda d: set_field(d, "joints.groups", {"legs": ["hip", "toe"]}), "unknown joint 'toe'"),
    (lambda d: set_field(d, "ownership.vendor_writers", [d["ownership"]["vendor_writers"][0]] * 2),
     "must not repeat a writer id"),
])
def test_rules_across_fields(change, message):
    document = complete_document()
    change(document)
    with pytest.raises(ManifestError, match=message):
        validate_manifest(document)


def test_a_writer_that_is_partly_unverified_is_pending():
    document = complete_document()
    set_field(document, "ownership.vendor_writers[1].start", None)
    manifest = validate_manifest(document)
    assert manifest.pending == ("ownership.vendor_writers[1].start",)
    assert manifest.ownership is None


def test_load_accepts_a_directory_or_the_file(tmp_path):
    (tmp_path / "adapter.yaml").write_text(yaml.safe_dump(complete_document()), encoding="utf-8")
    assert load_manifest(tmp_path).ready
    assert load_manifest(tmp_path / "adapter.yaml").ready


@pytest.mark.parametrize(("text", "message"), [
    ("adapter: {id: a, id: b}\n", "duplicate key 'id'"),
    ("ownership: {vendor_writers: null}\nownership: {}\n", "duplicate key 'ownership'"),
    ("1: {x: y}\nadapter: {id: a}\n", "keys must be strings"),
])
def test_load_rejects_duplicate_and_non_string_keys(tmp_path, text, message):
    path = tmp_path / "adapter.yaml"
    path.write_text(text, encoding="utf-8")
    with pytest.raises(ManifestError, match=message):
        load_manifest(path)


def test_load_reports_an_unreadable_or_broken_file(tmp_path):
    with pytest.raises(ManifestError, match="Cannot read adapter manifest"):
        load_manifest(tmp_path / "missing")
    broken = tmp_path / "broken.yaml"
    broken.write_text("adapter: [unterminated\n", encoding="utf-8")
    with pytest.raises(ManifestError, match="Invalid YAML"):
        load_manifest(broken)


def test_q1_placeholder_is_not_ready_and_carries_only_cleared_facts():
    manifest = load_manifest(Q1)
    assert manifest.id == "q1"
    assert manifest.document["adapter"]["interface_version"] == ADAPTER_INTERFACE_VERSION
    assert manifest.document["robot"]["model"] == "Q1_v2d0"
    assert not manifest.ready
    assert manifest.ownership is None
    filled = {section for section in SCHEMA
              if any(value is not None for value in _leaves(manifest.document[section]))}
    assert filled == {"adapter", "robot", "capabilities", "ownership"}
    filled_keys = {
        (section, key)
        for section in ("adapter", "robot", "capabilities")
        for key, value in manifest.document[section].items()
        if value is not None
    }
    # The command mode waits until it is verified where the device runs the PD.
    assert filled_keys == {
        ("adapter", "id"), ("adapter", "version"), ("adapter", "interface_version"),
        ("robot", "model"), ("capabilities", "sensors"),
    }
    ownership = manifest.document["ownership"]
    assert ownership["vendor_writers"] == Q1_WRITERS
    rest = {key: value for key, value in ownership.items() if key != "vendor_writers"}
    assert all(value is None for value in _leaves(rest))


def _leaves(value):
    if isinstance(value, dict):
        for item in value.values():
            yield from _leaves(item)
    elif isinstance(value, list):
        for item in value:
            yield from _leaves(item)
    else:
        yield value
