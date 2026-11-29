"""Command-line interface for Linker recorded episodes."""
import argparse
from pathlib import Path

from . import __version__
from .config import config_dir


def main(argv=None):
    parser = argparse.ArgumentParser(prog="linker-sim-viser")
    parser.add_argument("--version", action="version", version="%(prog)s " + __version__)
    sub = parser.add_subparsers(dest="command", required=True)
    replay = sub.add_parser("replay", help="play an episode in a browser")
    replay.add_argument("--robot", default="a7_lite_l6_dc", help="bundled config name or YAML path")
    source = replay.add_mutually_exclusive_group(required=True)
    source.add_argument("--episode", type=Path)
    source.add_argument("--demo", action="store_true", help="play the bundled synthetic L6 episode")
    sub.add_parser("doctor", help="validate workstation resources and decode the bundled episode")
    replay.add_argument("--viewer-config", type=Path)
    replay.add_argument("--port", type=int)
    sub.add_parser("convert-umi", add_help=False, help="convert an MCAP recording (umi extra)")
    args, rest = parser.parse_known_args(argv)
    if args.command == "convert-umi":
        from .umi import main as convert_episode
        return convert_episode(rest)
    if rest:
        parser.error(f"unrecognized arguments: {' '.join(rest)}")
    from .doctor import DEMO, doctor
    if args.command == "doctor":
        doctor()
        return 0
    if args.demo and args.robot != "a7_lite_l6_dc":
        parser.error("the synthetic demo uses --robot a7_lite_l6_dc")
    robot = Path(args.robot)
    if robot.suffix not in (".yaml", ".yml"):
        robot = config_dir() / "robots" / f"{args.robot}.yaml"
    if not robot.is_file():
        parser.error(f"robot configuration does not exist: {robot}")
    from .app import run
    run(robot, DEMO if args.demo else args.episode, args.viewer_config, args.port)
    return 0
