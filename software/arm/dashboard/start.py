"""Starts the arm dashboard. The first run installs what it needs into .venv, next to this file.

    python3 start.py        (on Windows: python start.py)
"""

import os
import subprocess
import sys
import venv
from pathlib import Path

HERE = Path(__file__).resolve().parent
VENV = HERE / '.venv'
PYTHON = VENV / ('Scripts/python.exe' if os.name == 'nt' else 'bin/python')
NEEDS = HERE / 'requirements.txt'
INSTALLED = VENV / 'installed.txt'      # copy of requirements.txt from the last install


def main():
    if sys.version_info < (3, 10):
        sys.exit(f'This needs Python 3.10 or newer. You have {sys.version.split()[0]}.')
    if not PYTHON.exists() or not INSTALLED.exists() or INSTALLED.read_text() != NEEDS.read_text():
        print('Setting up, which takes about a minute and only happens once...')
        try:
            venv.create(VENV, with_pip=True, clear=True)
        except subprocess.CalledProcessError:
            sys.exit('Python could not make a virtual environment. On Ubuntu, run '
                     '"sudo apt install python3-venv", then run this again.')
        done = subprocess.run([PYTHON, '-m', 'pip', 'install', '--quiet',
                               '--disable-pip-version-check', '-r', NEEDS])
        if done.returncode:
            sys.exit('Setup failed. Check your internet connection and run this again.')
        INSTALLED.write_text(NEEDS.read_text())
    server = subprocess.Popen([PYTHON, HERE / 'server.py', *sys.argv[1:]])
    while True:
        try:
            sys.exit(server.wait())
        except KeyboardInterrupt:
            pass        # Ctrl+C reaches the server too, so let it finish tidying up


if __name__ == '__main__':
    main()
