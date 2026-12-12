"""Host-side per-robot USB migration state."""
import json
from pathlib import Path

STATE = Path.home()/'.config/worm_fleet'


def record(rid):
    if rid not in range(1, 7):
        raise ValueError('Expected worm ID 1..6')
    return STATE/('worm%d.json' % rid)


def address(rid):
    path = record(rid)
    active = path.exists() and json.loads(path.read_text()).get('active') is True
    return '192.168.1.%d' % ((150 if active else 140)+rid)


if __name__ == '__main__':
    import sys
    print(address(int(sys.argv[1])))
