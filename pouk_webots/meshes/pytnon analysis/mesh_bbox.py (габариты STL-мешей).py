"""Габариты STL-мешей сцены с учётом масштаба из POUK.wbt.

Запуск без аргументов (в том числе из отладчика редактора):
    python mesh_bbox.py
Скрипт сам ищет вверх по каталогам папку worlds/POUK.wbt и папку meshes, читает масштаб каждого
меша из узлов Transform в сцене и печатает габариты в метрах.

Запуск с аргументами (необязательно):
    python mesh_bbox.py <файл.wbt> <каталог_meshes>
"""
import pathlib
import re
import struct
import sys


def read_stl(path):
    data = pathlib.Path(path).read_bytes()
    n = struct.unpack('<I', data[80:84])[0] if len(data) >= 84 else 0
    if len(data) == 84 + 50 * n:                       # бинарный STL
        pts = []
        for i in range(n):
            off = 84 + 50 * i + 12
            pts += [struct.unpack('<3f', data[off + 12 * k: off + 12 * k + 12]) for k in range(3)]
        return pts
    txt = data.decode('utf8', 'ignore')                # ASCII STL
    return [tuple(map(float, m)) for m in re.findall(r'vertex\s+(\S+)\s+(\S+)\s+(\S+)', txt)]


def find_inputs(start):
    """Ищет worlds/*.wbt и meshes, поднимаясь от каталога скрипта вверх."""
    for d in [start] + list(start.parents):
        worlds, meshes = d / 'worlds', d / 'meshes'
        wbt = sorted(worlds.glob('*.wbt')) if worlds.is_dir() else []
        if not wbt:
            wbt = sorted(d.glob('*.wbt'))
        if wbt and meshes.is_dir():
            pref = [w for w in wbt if w.name == 'POUK.wbt']
            return (pref or wbt)[0], meshes
        if meshes.is_dir() and any(meshes.glob('*.stl')) and d.name == 'meshes':
            return None, meshes
    return None, None


def scales_from_wbt(wbt):
    """Словарь: имя STL -> масштаб (sx, sy, sz) из ближайшего перед ним узла scale."""
    txt = pathlib.Path(wbt).read_text(encoding='utf8', errors='ignore')
    out = {}
    for m in re.finditer(r'scale\s+(\S+)\s+(\S+)\s+(\S+)(.{0,600}?)meshes/([^"\']+?\.stl)', txt, re.S):
        out.setdefault(m.group(5), tuple(float(m.group(i)) for i in (1, 2, 3)))
    return out


def main():
    here = pathlib.Path(__file__).resolve().parent
    if len(sys.argv) >= 3:
        wbt, meshes = pathlib.Path(sys.argv[1]), pathlib.Path(sys.argv[2])
    else:
        wbt, meshes = find_inputs(here)
    if meshes is None:
        print('Не найдена папка meshes. Запустите: python mesh_bbox.py <файл.wbt> <каталог_meshes>')
        return
    scales = scales_from_wbt(wbt) if wbt else {}
    print('сцена :', wbt)
    print('meshes:', meshes)
    for f in sorted(meshes.glob('*.stl')):
        pts = read_stl(f)
        if not pts:
            print(f.name, 'пусто')
            continue
        s = scales.get(f.name, (1.0, 1.0, 1.0))
        lo = [min(v[i] for v in pts) * s[i] for i in range(3)]
        hi = [max(v[i] for v in pts) * s[i] for i in range(3)]
        print(f.name)
        print('  масштаб из сцены:', s if f.name in scales else 'не найден (принят 1)')
        print('  min, м:', [round(x, 4) for x in lo], ' max, м:', [round(x, 4) for x in hi])
        print('  размер x, y, z, м:', [round(h - l, 4) for l, h in zip(lo, hi)])


main()