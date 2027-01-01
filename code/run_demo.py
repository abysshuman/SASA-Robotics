"""Single portable entrypoint; all paths resolve beside this file, not the CWD."""
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent / "runtime"))
from view_v18_v24_composed import main

if __name__ == "__main__":
    main()
