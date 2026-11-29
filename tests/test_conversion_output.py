import json

import numpy as np
import pytest

from linker_sim_viser.conversion_output import publish_episode


def test_existing_episode_survives_retry_and_failed_conversion(tmp_path):
    out = tmp_path / "out"
    bag = tmp_path / "bag"
    bag.mkdir()
    def publish(value, force=False):
        publish_episode(out, bag, force, {"qpos": [value]}, {"value": value})
    publish(1)
    with pytest.raises(FileExistsError):
        publish(2)
    with pytest.raises(TypeError):
        publish_episode(out, bag, True, {}, {"bad": object()})
    assert json.loads((out / "metadata.json").read_text()) == {"value": 1}
    publish(2, True)
    backup, = tmp_path.glob("out.backup-*")
    for path, value in [(backup, 1), (out, 2)]:
        with np.load(path / "telemetry.npz") as data:
            assert data["qpos"].tolist() == [value]
    with pytest.raises(ValueError):
        publish_episode(bag, bag, True, {}, {})
