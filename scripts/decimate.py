#!/usr/bin/env python3
"""Shrink binary STL meshes for the browser by vertex clustering (stdlib only).

Usage: decimate.py <mesh dir from lekiwi_description> <out dir>
"""
import struct
import sys
from pathlib import Path

CELL_MM = 1.8


def decimate(data: bytes, cell: float) -> bytes:
    """Merge vertices that share a grid cell and drop the triangles that collapse."""
    count = struct.unpack_from('<I', data, 80)[0]
    assert len(data) == 84 + 50 * count, 'not a binary STL'
    reps, faces = {}, {}
    for i in range(count):
        v = struct.unpack_from('<9f', data, 84 + 50 * i + 12)
        keys = []
        for j in (0, 3, 6):
            key = tuple(round(c / cell) for c in v[j:j + 3])
            reps.setdefault(key, v[j:j + 3])
            keys.append(key)
        if len(set(keys)) == 3:
            faces.setdefault(frozenset(keys), keys)
    out = bytearray(80) + struct.pack('<I', len(faces))
    for keys in faces.values():
        a, b, c = (reps[k] for k in keys)
        u = [b[i] - a[i] for i in range(3)]
        w = [c[i] - a[i] for i in range(3)]
        n = (u[1] * w[2] - u[2] * w[1], u[2] * w[0] - u[0] * w[2], u[0] * w[1] - u[1] * w[0])
        length = sum(x * x for x in n) ** 0.5 or 1.0
        out += struct.pack('<12fH', *(x / length for x in n), *a, *b, *c, 0)
    return bytes(out)


def cell_size(data: bytes) -> float:
    """CELL_MM in the mesh's own unit: a robot part wider than 5 units is in millimetres."""
    count = struct.unpack_from('<I', data, 80)[0]
    xs = [struct.unpack_from('<f', data, 84 + 50 * i + 12)[0] for i in range(count)]
    return CELL_MM if max(xs) - min(xs) > 5 else CELL_MM / 1000


if __name__ == '__main__':
    source, target = Path(sys.argv[1]), Path(sys.argv[2])
    target.mkdir(parents=True, exist_ok=True)
    for path in sorted(source.glob('*.stl')):
        if path.stem.endswith('_mujoco'):
            continue
        data = path.read_bytes()
        small = decimate(data, cell_size(data))
        (target / path.name).write_bytes(small)
        print(f'{path.name}: {len(data) >> 10} kB -> {len(small) >> 10} kB')
