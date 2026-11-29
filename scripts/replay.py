"""Compatibility entry point for checkout users."""
import sys
from linker_sim_viser.cli import main

if __name__ == "__main__":
    raise SystemExit(main(["replay", *sys.argv[1:]]))
