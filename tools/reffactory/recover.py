# SPDX-License-Identifier: GPL-3.0-or-later
"""Restore a reviewed data-v3 transaction from its persistent backup."""
import argparse
import subprocess

from .publish import SCRATCH, recover


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("backup")
    parser.add_argument("--go", action="store_true", required=True, help="restore live metadata")
    try:
        recover(parser.parse_args().backup, SCRATCH / "locks")
    except (OSError, subprocess.CalledProcessError, ValueError):
        parser.error("restore incomplete or conflicting metadata, review live files and saved backup")
