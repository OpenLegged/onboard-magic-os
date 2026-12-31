import json

import pytest

from scripts.compare_startup import group


def test_comparison_uses_wall_time_and_excludes_private_log_lines(tmp_path):
    path = tmp_path / "run.log"
    record = dict(phases_ms=dict(host=1, prepare=1, ros=4, policy=5),
                  policy_ros_overlap_ms=3, to_first_request_ms=9,
                  first_request_to_publish_ms=2, to_first_publish_ms=11)
    path.write_text("private information\nomo-startup: " + json.dumps(record))
    result = group([path])
    assert "private" not in str(result)
    assert result["timings"]["to_first_publish_ms"]["p50"] == 11
    for invalid in (dict(policy_ros_overlap_ms=5), dict(failed_phase="policy"),
                    dict(first_request_to_publish_ms=-1), dict(to_first_publish_ms=True)):
        path.write_text("omo-startup: " + json.dumps({**record, **invalid}))
        with pytest.raises(ValueError):
            group([path])
