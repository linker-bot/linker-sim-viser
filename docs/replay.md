# Replay guide

## Viewer config

`configs/viewer.yaml` holds playback + annotation defaults (override with `--viewer-config PATH`). The two visual annotations are **off by default** — enable them here as you wish:

```yaml
shadows: true        # default light casts shadows (default: true — see below)
trails:
  enabled: true      # comet EE motion trail per configured ee_frame (default: false)
  max_points: 500    # length of the visible tail, in frames; older points slide off
keyposes:
  enabled: true      # 3D "grasp_close@N" / "release@N" stamps at detected grasp/release events (default: false)
```

### Playback performance

The measurement reported in [PR #16](https://github.com/linker-bot/linker-sim-viser/pull/16) used about 4 ms of server time per frame and 0.2 MB/s at 30 fps. The tested scenes had 1.4–1.9 million triangles. Client GPU, display resolution and shadows affect the resulting frame rate.

Two knobs matter if playback is laggy:

- **`shadows: false`**. Shadows are on by default, matching viser, so the picture is unchanged out of the box. Viser's default light casts a 3-cascade 1024² PCSS shadow map that it recomputes every frame, so shadows make each frame draw the scene ~4× (one colour pass + three shadow depth passes). Turning them off is the single largest win on a GPU-bound client.
- **`?fixedDpr=0.5`** on the viewer URL (e.g. `http://localhost:8080/?fixedDpr=0.5`), or the "Device Pixel Ratio" dropdown in viser's dev panel. Viser's adaptive DPR never drops below 0.75 × `devicePixelRatio`, so a GPU-bound client on a HiDPI display cannot rescue itself.

If it is still slow, check `chrome://gpu` — a browser that has fallen back to software WebGL renders this scene at single-digit fps regardless of config.

`trails.max_points` caps the visible tail at that many frames (500 ≈ 16.7 s at 30 fps), which keeps per-frame trail cost flat instead of growing with episode length.

## Adding a new robot config

`configs/robots/*.yaml` maps npz columns to URDF joints and declares which links to trail:

```yaml
urdf_path: relative/or/absolute/path/to/workstation.urdf

streams:
  - key: qpos           # npz key
    slice: [0, 7]       # column range (optional)
    joints:             # URDF joint names in column order — authoritative
      - arm_left_L1_Joint
      - ...
  - key: qpos
    slice: [14, 20]
    joints: [...]
    decoder: {kind: linkerhand_l6, side: left, sdk_range: [0, 255]}

ee_frames:
  - {label: left_tcp,  link: hand_left_lh_hand_base_link,  color: [80, 140, 220]}
  - {label: right_tcp, link: hand_right_rh_hand_base_link, color: [230, 130, 60]}
```

## Recordings and configurations

Pass the directory containing both `telemetry.npz` and `metadata.json` to `replay --episode`. The configured streams must be two-dimensional with the same positive frame count. Supply a positive `dt` (seconds) or `fps`; recordings without timing default to 30 Hz. Extra columns may be intentionally unused. The four DC configs cover A7 Lite with L6, O6, L20 Lite or L25 hands. The two L6 UMI configs drive the selected side only. The optional raw/active slot layout matters for L25 recordings.

Hand angles use the asset decoder's approximate `linear-fit-v0` convention. The viewer preserves sensor spikes in joint trajectories. Keypose stamps use the four finger MCP flexion channels and a median filter. They show opening and closing, and have no independent confirmation of object contact. UMI episodes carry decoded radians and do not supply raw SDK channels for these stamps. Trails use FK in the workstation frame. Camera placement and trail dimensions are tuned for A7 Lite.

## UMI-Dex conversion

Install the optional converter with `uv sync --locked --extra umi`. Input is a directory of MCAP segments with wrist poses and L6 hand packets. Select the side recorded in the bag. For a percent-encoded recording, add `--sdk-max 100`. Inspect the printed IK residual for each conversion.

```bash
uv run --extra umi linker-sim-viser convert-umi --episode bags/left --side left --output converted/left
uv run linker-sim-viser replay --robot a7_lite_l6_umi_left --episode converted/left
uv run --extra umi linker-sim-viser convert-umi --episode bags/right --side right --output converted/right
uv run linker-sim-viser replay --robot a7_lite_l6_umi_right --episode converted/right
```

An existing output stops conversion. Explicit `--force` keeps the previous result in a sibling backup. Use `convert-umi --help` for anchor and IK options. Each replay opens one episode. Manual annotation editing, camera synchronization and multi-episode browsing are outside the current viewer.

## Install a release wheel

Initialize the asset checkout and fetch its Git LFS files as in the quick start. From the repository, install the downloaded wheel and the pinned assets into the same Python environment:

```bash
uv venv
uv pip install -e ./packages/linker-robot-assets /path/to/linker_sim_viser-0.1.0-py3-none-any.whl
source .venv/bin/activate
cd /tmp
linker-sim-viser doctor
linker-sim-viser replay --demo
```

## Development

Run `uv sync --locked --extra dev --extra umi` and `uv run --no-sync pytest -q`. The synthetic demo exercises the loader on every checkout. The additional hardware-recording tests use a local `data/episode_000000` when available.
