"""Publish a complete converted episode and preserve previous conversions."""

from pathlib import Path
from tempfile import TemporaryDirectory
from uuid import uuid4

import json
import numpy as np


def check_output(output: Path, source: Path, force: bool) -> None:
    if output.resolve() == source.resolve() or output.is_symlink():
        raise ValueError(f"Choose a separate output directory: {output}")
    if not output.exists():
        return
    if not force:
        raise FileExistsError(f"{output} already exists. Choose another --output or use --force.")
    names = {entry.name for entry in output.iterdir()} if output.is_dir() else set()
    if names != {"telemetry.npz", "metadata.json"}:
        raise ValueError(f"{output} is not a dedicated episode output directory")


def publish_episode(output: Path, source: Path, force: bool, telemetry: dict, metadata: dict) -> None:
    output.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=output.parent, prefix=".umi-") as staging:
        ready = Path(staging) / "episode"
        ready.mkdir()
        np.savez(ready / "telemetry.npz", **telemetry)
        (ready / "metadata.json").write_text(json.dumps(metadata, indent=2))
        check_output(output, source, force)
        backup = None
        if force and output.exists():
            backup = output.with_name(f"{output.name}.backup-{uuid4().hex}")
            output.rename(backup)
            print(f"[umi] previous episode preserved at {backup}", flush=True)
        try:
            ready.rename(output)
        except OSError:
            if backup is not None and not output.exists():
                backup.rename(output)
            raise
