#!/usr/bin/env python3
"""Un turno a mano, sin gestos.

    ./run.sh moves/pick_tile.py 4                # pide el 4 a visión, recoge y coloca
    ./run.sh moves/pick_tile.py 4 --dry-run      # solo imprime las poses
    ./run.sh moves/pick_tile.py --answer '{"found": true, "pick": {...}, "place": {...}}'
    ./run.sh moves/pick_tile.py 4 --z 0.21       # otra altura de agarre
"""

import argparse
import json

from core import poses
from core.pick_and_place import play_turn
from core.robot import Robot


def main() -> None:
    parser = argparse.ArgumentParser(description="Pick one tile and place it in the game")
    parser.add_argument("number", type=int, nargs="?", help="number 0-6 to ask tile vision for")
    parser.add_argument("--answer", help="vision answer (JSON) to use instead of asking")
    parser.add_argument("--dry-run", action="store_true", help="print the poses, do not move")
    parser.add_argument("--z", type=float, default=poses.GRASP_Z_M,
                        help=f"tool0 height at the grasp, m (default {poses.GRASP_Z_M})")
    args = parser.parse_args()
    if args.number is None and not args.answer:
        parser.error("give a number or --answer")

    answer = json.loads(args.answer) if args.answer else None
    with Robot() as robot:
        try:
            play_turn(robot, args.number, answer, args.z, args.dry_run)
        except (TimeoutError, KeyError, ValueError) as e:
            robot.status("ERROR", str(e))
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()
