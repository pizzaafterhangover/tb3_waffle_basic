"""Removes the shared memory ports of Fast DDS that killed nodes left broken: python3 locks.py. bench.py and the start script of the real robot use it."""
import os
import time
from pathlib import Path


def broken_ports(shm='/dev/shm', age=10):
    """Remove Fast DDS ports that stayed empty because their maker was killed, and return their names.

    All ROS domains of a machine share the ports from 7000 on, so one empty file hangs every node that gets its number.
    """
    found = []
    for path in Path(shm).glob('fastdds_port*'):
        if path.name.endswith('_el'):  # these are always empty
            continue
        try:
            state = path.stat()
            if state.st_size == 0 and state.st_uid == os.getuid() and time.time() - state.st_mtime > age:
                path.unlink()
                Path(shm, f'sem.{path.name}_mutex').unlink(missing_ok=True)
                found.append(path.name)
        except FileNotFoundError:
            pass
    try:
        locks = {path for path in Path(shm).glob('sem.fastdds_port*_mutex') if path.stat().st_uid == os.getuid()}
        for _ in range(10):  # a living node holds the lock for microseconds; a killed one for ever, and then all nodes with this port hang
            locks = {path for path in locks if path.read_bytes()[:4] == bytes(4)}
            time.sleep(0.05 if locks else 0)
    except FileNotFoundError:  # another lane cleans up right now
        locks = set()
    for path in locks:  # "fastdds shm clean" leaves these
        name = path.name[len('sem.'):-len('_mutex')]
        for file in (path, Path(shm, name), Path(shm, name + '_el')):
            file.unlink(missing_ok=True)
        found.append(name)
    return found


if __name__ == '__main__':
    for name in broken_ports():
        print('강제로 꺼진 노드가 남긴 공유 메모리 잠금을 지웠습니다:', name)
