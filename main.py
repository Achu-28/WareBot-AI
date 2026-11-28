#!/usr/bin/env python3
"""
WareBot AI - intelligent planning for warehouse robots
======================================================

    python main.py              start the visual dashboard (opens your browser)
    python main.py --cli        text-only demonstration in the terminal
    python main.py --port 9000  use another port
    python benchmark.py         reproduce the performance comparison (CSV + charts)
    python -m unittest discover -s tests     run the correctness tests

Only the Python standard library is needed (Python 3.8 or newer).
"""
import argparse
import sys

if sys.version_info < (3, 8):
    sys.exit("WareBot AI needs Python 3.8 or newer.")

from warebot.cli import demo          # noqa: E402
from warebot.server import run        # noqa: E402


def main():
    parser = argparse.ArgumentParser(description="WareBot AI - warehouse robot planner")
    parser.add_argument("--cli", action="store_true", help="run the text demonstration instead of the dashboard")
    parser.add_argument("--port", type=int, default=8765, help="port for the dashboard (default 8765)")
    parser.add_argument("--no-browser", action="store_true", help="do not open the browser automatically")
    args = parser.parse_args()
    if args.cli:
        demo()
    else:
        run(args.port, open_browser=not args.no_browser)


if __name__ == "__main__":
    main()
