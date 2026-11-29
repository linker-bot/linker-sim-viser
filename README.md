# linker-sim-viser

[English](README.md) · [简体中文](README_zh.md)

Part of [Linker Sim](https://github.com/linker-bot/linker-sim) · Recorded arm and hand replay

![LinkerBot and Viser](docs/images/banner.png)

Replay recorded LinkerBot arm and hand movements in a browser. Scrub through a single SDK episode, see the workstation pose at each frame, and optionally plot tool trails and hand opening or closing events. The viewer includes six A7 Lite configurations.

For CPU physics and interactive control, see [linker-sim-mujoco](https://github.com/linker-bot/linker-sim-mujoco). Its Viser viewer displays live simulation state. For GPU simulation and training, see [linker-sim-isaac](https://github.com/linker-bot/linker-sim-isaac).

## Quick start

Install Python 3.11 or later, uv and Git LFS. Fetch the pinned model and meshes, then play the included synthetic episode:

```bash
git lfs install
git clone --recurse-submodules https://github.com/linker-bot/linker-sim-viser.git
cd linker-sim-viser
git -C packages/linker-robot-assets lfs pull
uv sync --locked
uv run linker-sim-viser doctor
uv run linker-sim-viser replay --demo
```

`doctor` checks six workstation configurations and prints `All checks passed.`. Open the URL printed by `replay` and click **Play**. The left hand closes at frame 60 and opens again by frame 120. Drag **Frame** to inspect a pose. To play your own recording, use `uv run linker-sim-viser replay --robot a7_lite_l6_dc --episode path/to/episode`.

## Workstation architecture

![Recorded data flows through stream mapping, hand decoding and forward kinematics into the browser timeline, robot model and optional overlays.](docs/images/workstation-architecture-en.gif)

## Documentation

- [Replay controls, robot configuration and recording format](docs/replay.md)
- [Convert a left- or right-hand UMI-Dex MCAP recording](docs/replay.md#umi-dex-conversion)
- [Install the release wheel](docs/replay.md#install-a-release-wheel) · [Run the tests](docs/replay.md#development)

## Versions

| Component | Version |
| --- | --- |
| Python distribution and CLI | `linker-sim-viser` 0.1.0 · [GitHub Releases](https://github.com/linker-bot/linker-sim-viser/releases) |
| Python import | `linker_sim_viser` · Python ≥3.11 |
| Locked viewer dependencies | Viser 1.1.0 · yourdfpy 0.0.60 |
| Recorded episode | SDK format 1.4 · `telemetry.npz` and `metadata.json` |
| Robot assets and decoders | [linker-sim-assets at 321a1af](https://github.com/linker-bot/linker-sim-assets/tree/321a1afc4db70ec5366eafc556f03626e6e848ba) |

## License

The viewer and bundled synthetic episode use the [MIT License](LICENSE). See [third-party notices](THIRD_PARTY_NOTICES.md) for dependencies and workstation assets.
