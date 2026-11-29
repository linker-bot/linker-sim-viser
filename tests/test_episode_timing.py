import json

import numpy as np
import pytest

from linker_sim_viser.config import RobotConfig, StreamSpec
from linker_sim_viser.episode import load_episode


def load(path, metadata, **streams):
    (path / "metadata.json").write_text(json.dumps(metadata))
    np.savez(path / "telemetry.npz", ignored=np.array("scalar"), **streams)
    robot = RobotConfig(path, [StreamSpec(k, [k], (0, 1)) for k in streams])
    return load_episode(path, robot)


def test_use_configured_stream_not_first_archive_member(tmp_path):
    assert load(tmp_path, {}, arm=np.zeros((4, 2))).n_frames == 4


@pytest.mark.parametrize("meta,streams,match", [
    ({"frame_count": 3}, {"arm": np.zeros((2, 3))}, "frame_count=3"),
    ({}, {"arm": np.zeros((2, 1)), "hand": np.zeros((1, 2))}, "hand.*1 frames.*2"),
    ({}, {"arm": np.zeros((0, 3))}, "nonempty"),
    ({}, {"arm": np.zeros(3)}, "nonempty"),
    ({"dt": 0}, {"arm": np.ones((1, 1))}, "dt"),
    ({"fps": float("nan")}, {"arm": np.ones((1, 1))}, "fps"),
])
def test_invalid_timeline_reports_source(tmp_path, meta, streams, match):
    with pytest.raises(ValueError, match=match):
        load(tmp_path, meta, **streams)
