"""
Helmet Impact Sensor - main menu
================================
    python helmet.py

One menu for everything: check the sensors, calibrate, record drops, train the AI and
upload the programs to the boards. Each option just runs the matching script for you.
"""

import importlib.util
import os
import shutil
import subprocess
import sys
from pathlib import Path

PROJECT = Path(__file__).resolve().parent
LOGGER = PROJECT / "logger" / "helmet_logger.py"
TRAINER = PROJECT / "analysis" / "phase2_ml.py"
RESULTS = PROJECT / "analysis" / "results_200g"

if os.name == "nt":
    os.system("")  # turns on colours in the Windows terminal
RED, YELLOW, GREEN, BOLD, RESET = "\033[91m", "\033[93m", "\033[92m", "\033[1m", "\033[0m"

# menu key -> (PlatformIO environment, which board to plug in)
BOARDS = {
    "1": ("sender_outside", "OUTSIDE sensor board (on the shell)"),
    "2": ("sender_inside", "INSIDE sensor board (on the head)"),
    "3": ("receiver", "RECEIVER board (stays plugged into the laptop)"),
}


def run(*command):
    """Run a program and wait for it. Ctrl+C stops that program, not this menu."""
    try:
        return subprocess.run([str(c) for c in command], cwd=PROJECT).returncode == 0
    except KeyboardInterrupt:
        print()
        return False


def have(*modules):
    """Check the Python packages an option needs, and say how to install them if missing."""
    missing = [m for m in modules if importlib.util.find_spec(m) is None]
    if missing:
        print(f"\n{RED}Some Python packages are missing.{RESET} Install them with:\n"
              f"  {BOLD}python -m pip install -r requirements.txt{RESET}")
    return not missing


def logger(*options):
    if have("serial"):
        run(sys.executable, LOGGER, *options)


def train():
    if not have("numpy", "pandas", "sklearn", "matplotlib", "joblib"):
        return
    print("\n  Train on which drops?")
    print("  1 = new drops, both sensors 200 g   (Enter)")
    print("  2 = new drops + the first 115 drops")
    choice = input("> ").strip()
    if choice in ("", "1", "2"):
        run(sys.executable, TRAINER, "--data", "all" if choice == "2" else "new")
    else:
        print(f"  {YELLOW}Please pick 1 or 2.{RESET}")


def find_pio():
    """PlatformIO: on the PATH, inside the VS Code extension's folder, or installed with pip."""
    on_path = shutil.which("pio")
    if on_path:
        return [on_path]
    for p in ("Scripts/pio.exe", "bin/pio"):
        path = Path.home() / ".platformio" / "penv" / p
        if path.exists():
            return [path]
    if importlib.util.find_spec("platformio"):
        return [sys.executable, "-m", "platformio"]
    return None


def upload():
    pio = find_pio()
    if not pio:
        print(f"\n{RED}PlatformIO not found.{RESET} Install the PlatformIO IDE extension in VS Code, then try again.")
        return
    print("\n  Upload to which board?")
    for key, (_, board) in BOARDS.items():
        print(f"  {key} = {board}")
    choice = input("  (Enter = back)\n> ").strip()
    if choice not in BOARDS:
        return
    env, board = BOARDS[choice]
    input(f"\n  Plug in ONLY the {BOLD}{board}{RESET} by USB, then press Enter...")
    if run(*pio, "run", "-e", env, "-t", "upload"):
        print(f"\n  {GREEN}{BOLD}Done.{RESET} Put a label on it: {board}")
    else:
        print(f"\n  {RED}Upload didn't work.{RESET} Hold the BOOT button on the board while plugging it in, "
              "then try again.")


def open_results():
    if not RESULTS.exists():
        print(f"  {YELLOW}No results yet - train the AI first.{RESET}")
    elif os.name == "nt":
        os.startfile(RESULTS)
    else:
        run("open" if sys.platform == "darwin" else "xdg-open", RESULTS)


MENU = [
    ("1", "Record drops", logger),
    ("2", "Check the sensors (live readings)", lambda: logger("--check")),
    ("3", "Calibrate (do this whenever a sensor is moved)", lambda: logger("--calibrate")),
    ("4", "See progress", lambda: logger("--progress")),
    ("5", "Train the AI", train),
    ("6", "Upload programs to the boards", upload),
    ("7", "Open the results folder", open_results),
]


def main():
    actions = {key: action for key, _, action in MENU}
    while True:
        print(f"\n{BOLD}=== HELMET IMPACT SENSOR {'=' * 40}{RESET}")
        for key, text, _ in MENU:
            print(f"  {BOLD}{key}{RESET}  {text}")
        print(f"  {BOLD}q{RESET}  Quit")
        choice = input("> ").strip().lower()
        if choice == "q":
            return
        if choice in actions:
            actions[choice]()
        elif choice:
            print(f"  {YELLOW}Please type a number from 1 to {len(MENU)}, or q.{RESET}")


if __name__ == "__main__":
    try:
        main()
    except (KeyboardInterrupt, EOFError):
        print("\nBye!")
