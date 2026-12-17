#!/usr/bin/env python3
"""Play a full simulated game in the browser on any computer: no ROS 2, no robot, no build.

    python tools/play_sim.py                    # opens http://localhost:8080
    python tools/play_sim.py --port 8081        # another port
    python tools/play_sim.py --sim-delay 0.2    # faster simulated robot moves
    python tools/play_sim.py --terminal         # the same game in the terminal (no browser)
    python tools/play_sim.py --no-open          # do not open the browser, just print the address

Needs Python 3.8 or newer with numpy and PyYAML (`pip install numpy pyyaml`). Works on
Windows, macOS and Linux, from any folder. The simulated robot makes every move it is asked to,
and the simulated camera reads the board perfectly. There is no physical board, so humans enter
moves on the map: click a ball, then a hole. Turn logs go to bags/games/ (git-ignored).
Ctrl-C in the terminal quits.
"""

import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    missing = []
    for mod, pkg in (('numpy', 'numpy'), ('yaml', 'pyyaml')):
        try:
            __import__(mod)
        except ImportError:
            missing.append(pkg)
    if missing:
        print(f'missing Python packages: {" ".join(missing)}\n'
              f'install them with:  {sys.executable} -m pip install {" ".join(missing)}')
        return 1
    for pkg in ('cc_game', 'cc_tools', 'cc_board'):
        sys.path.insert(0, os.path.join(ROOT, 'src', pkg))
    from cc_game.play import main as play

    if '--terminal' in argv:
        argv.remove('--terminal')
        return play(['--sim'] + argv)
    opener = ['--open']
    if '--no-open' in argv:                 # just print the address
        argv.remove('--no-open')
        opener = []
    return play(['--sim', '--ui'] + opener + argv)


if __name__ == '__main__':
    sys.exit(main())
