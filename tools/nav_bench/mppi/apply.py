#!/usr/bin/env python3
"""Writes a variant into a copy of the user's nav2.yaml by text, so the comments stay.   apply.py VARIANT OUT.yaml
Ends with a check: the file must load to exactly what lab.py tested."""
import json, re, sys, tempfile
from pathlib import Path
import yaml
import lab

variant, out = sys.argv[1], Path(sys.argv[2])
changes = dict(json.loads((lab.HERE / 'variants.json').read_text())[variant])
shim = changes.pop('shim', None)
lines = lab.BASE.read_text().split('\n')


def find(path):
    """Line of a key given by its full path of keys."""
    stack = []
    for i, l in enumerate(lines):
        m = re.match(r'( *)([A-Za-z_]\w*):', l)
        if m:
            while stack and stack[-1][0] >= len(m[1]):
                stack.pop()
            stack.append((len(m[1]), m[2]))
            if [k for _, k in stack] == path:
                return i
    return None


def full(key):
    top, *rest = key.replace('FollowPath.primary_controller', 'FollowPath').split('.')
    if top == 'FollowPath':
        return ['controller_server', 'ros__parameters', 'FollowPath', *rest]
    return [top, top, 'ros__parameters', *rest] if top.endswith('_costmap') else [top, 'ros__parameters', *rest]


text = lambda v: yaml.safe_dump(v, default_flow_style=True, width=10**6).split('\n...')[0].strip()
for key, value in changes.items():
    path = full(key); i = find(path)
    if i is None:  # a new key goes last in its block
        p = find(path[:-1]); assert p is not None, key
        depth = len(lines[p]) - len(lines[p].lstrip()) + 2; i = p + 1
        while i < len(lines) and (not lines[i].strip() or len(lines[i]) - len(lines[i].lstrip()) >= depth):
            i += 1
        while not lines[i - 1].strip():
            i -= 1
        lines.insert(i, ' ' * depth + f'{path[-1]}: {text(value)}')
    else:
        lines[i] = re.match(r' *\w+:', lines[i])[0] + ' ' + text(value)
if shim:
    a = find(['controller_server', 'ros__parameters', 'FollowPath']); b = a + 1
    while lines[b].startswith('      ') or not lines[b].strip():
        b += 1
    while not lines[b - 1].strip():
        b -= 1
    lines[a + 1:b] = ['      plugin: nav2_rotation_shim_controller::RotationShimController'] + [f'      {k}: {text(v)}' for k, v in shim.items()] \
        + ['      primary_controller:'] + ['  ' + l if l.strip() else l for l in lines[a + 1:b]]
out.write_text('\n'.join(lines))
with tempfile.TemporaryDirectory() as tmp:
    lab.make_prefix(Path(tmp), variant)
    want = yaml.safe_load(Path(tmp, 'share/tb3_nav2/config/nav2.yaml').read_text())
got = yaml.safe_load(out.read_text())


def differ(a, b, at=''):
    if isinstance(a, dict) and isinstance(b, dict):
        return [d for k in a.keys() | b.keys() for d in differ(a.get(k), b.get(k), f'{at}.{k}')]
    return [] if a == b else [(at, a, b)]


print('same as tested' if not differ(got, want) else differ(got, want))
