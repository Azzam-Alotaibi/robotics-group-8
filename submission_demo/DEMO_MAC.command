#!/bin/bash
cd -- "$(dirname -- "$0")" || exit 1
if [ -x .venv/bin/python ]; then
  .venv/bin/python run_demo.py --show
else
  python3 run_demo.py --show
fi
read -r -p "Press Enter to close."
