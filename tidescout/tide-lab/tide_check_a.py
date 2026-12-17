"""A-only Gazebo check. Run from the guest tide-lab directory."""
import json
import os
import sys
import tempfile
from pathlib import Path

def main():
    root = Path.cwd()
    sys.path.insert(0, str(root))
    import mission
    import tide_vision_v2 as v2
    goal = next(g for g in json.loads((root/'goals.json').read_text()) if g['region']=='A')
    out = Path(tempfile.mkdtemp(prefix='check-A-', dir=root))
    print('RESULTS', out, flush=True)
    os.environ.update(TIDE_SPEED='0', TIDE_VISION='1', TIDE_FAULT='mission', TIDE_PLANNER='nav2')
    mission.Confidence = v2.Confidence
    mission.aim = v2.aim
    ok = mission.inspect(goal, out, False)
    for name in ('vision.json','retry.json'):
        if not (out/name).exists():
            continue
        info = json.loads((out/name).read_text())
        last = (info['frames'] or [{}])[-1]
        print(name, 'delta_rad', info.get('delta_rad'), 'spin_ok', info.get('spin_ok'),
              'last', last.get('state'), 'offset', last.get('offset'), 'streak', last.get('streak'))
    print('A CONFIRMED' if ok else 'A HOLD')

if __name__ == '__main__':
    main()
