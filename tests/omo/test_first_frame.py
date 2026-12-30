import pytest

from scripts.first_frame import compare


def timing(path, rows):
    path.write_text("step,state,age_ms,first_output_ms,compute_ms,inference_ms\n" + rows)
    return path


def test_separate_first_steps_from_later_successful_publications(tmp_path):
    a = timing(tmp_path / "a", "1,sent,2,18,15,3\n2,sent,1,7,5,1\n3,waiting,2,,,\n")
    b = timing(tmp_path / "b", "1,sent,8,19,17,4\n")
    report = compare([a, b], 20)
    assert report["first_over_period_ratio"] == .5
    assert report["first"]["feedback_to_publish_ms"]["p95"] == 27
    assert report["first"]["non_inference_ms"]["p50"] == 12
    assert report["later_sent"] == report["later_unsent"] == 1
    assert report["later"]["compute_ms"]["p50"] == 5


@pytest.mark.parametrize("row", ["", "2,sent,1,2,1,1", "1,waiting,1,,,", "1,sent,1,2,1,nan",
                                 "1,sent,1,2,1,", "1,sent,1,2,1,2"])
def test_incomplete_or_invalid_run_is_not_a_cold_start(tmp_path, row):
    with pytest.raises(ValueError):
        compare([timing(tmp_path / "a", row)], 20)


def test_split_setup_without_guessing_it_for_legacy_logs(tmp_path):
    current = tmp_path / "new"
    current.write_text("step,state,age_ms,first_output_ms,compute_ms,inference_ms,measurement_setup_ms\n"
                       "1,sent,4,18,15,3,2.5\n")
    first = compare([current], 20)["first"]
    assert first["remaining_policy_ms"]["p50"] == 9.5
    with pytest.raises(ValueError, match="schemas"):
        compare([current, timing(tmp_path / "old", "1,sent,4,18,15,3")], 20)
