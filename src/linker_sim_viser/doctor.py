"""Validate an installed viewer, including the pinned workstation resources."""

from pathlib import Path
import xml.etree.ElementTree as ET

from .config import RobotConfig, config_dir, load_robot_config
from .episode import load_episode

DEMO = Path(__file__).resolve().parent / "demo"


def check_model(robot: RobotConfig, *, meshes: bool = True) -> None:
    root = ET.parse(robot.urdf_path).getroot()
    joints = {j.get("name") for j in root.findall("joint")
              if j.get("type") != "fixed" and j.find("mimic") is None}
    links = {link.get("name") for link in root.findall("link")}
    missing = {j for stream in robot.streams for j in stream.joints} - joints
    missing_links = {frame.link for frame in robot.ee_frames} - links
    if missing or missing_links:
        raise ValueError(f"{robot.urdf_path}: unknown actuated joints {sorted(missing)}, links {sorted(missing_links)}")
    if meshes:
        for name in sorted({mesh.attrib["filename"] for mesh in root.iter("mesh")}):
            path = robot.urdf_path.parent / name
            with path.open("rb") as handle:
                header = handle.read(100)
            if not header or header.startswith(b"version https://git-lfs.github.com/spec/"):
                raise ValueError(f"{path}: missing mesh content. Run git -C packages/linker-robot-assets lfs pull")


def doctor():
    for path in sorted((config_dir() / "robots").glob("*.yaml")):
        check_model(load_robot_config(path))
        print(f"{path.stem}: URDF, joints, links and meshes OK")
    episode = load_episode(DEMO, load_robot_config(config_dir() / "robots/a7_lite_l6_dc.yaml"))
    print(f"Synthetic episode: {episode.n_frames} frames, {len(episode.joint_positions)} joints")
    print("All checks passed.")
