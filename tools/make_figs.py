#!/usr/bin/env python3
"""
Labirent genel gorunum figurleri uretir (SDF duvarlarindan, ustten).

Her labirent icin docs/img/maze_<x>_genel.png: duvarlar, kirmizi hedef, celdiriciler,
baslangic. Headless WSL'de RViz/Gazebo ekran goruntusu alinamadigindan rapor/README
icin gorsel kanit olarak bu uretilen figurler kullanilir.

Kullanim: python3 tools/make_figs.py worlds docs/img
"""
import sys
import xml.etree.ElementTree as ET

import matplotlib
matplotlib.use('Agg')
import matplotlib.patches as mpatches   # noqa: E402
import matplotlib.pyplot as plt         # noqa: E402


def load_models(path):
    """Sdf'den (ad, cx, cy, sx, sy) kutularini oku."""
    tree = ET.parse(path)
    out = []
    for m in tree.getroot().find('world').findall('model'):
        nm = m.get('name')
        pose = m.find('pose')
        box = m.find('.//box/size')
        if pose is None or box is None:
            continue
        p = pose.text.split()
        b = box.text.split()
        out.append((nm, float(p[0]), float(p[1]), float(b[0]), float(b[1])))
    return out


def read_info(path):
    """maze_<x>.info'yu sozluk olarak oku."""
    info = {}
    with open(path) as f:
        for line in f:
            if ':' in line:
                k, v = line.split(':', 1)
                info[k.strip()] = v.strip()
    return info


def draw(maze, worlds, out_dir):
    """Bir labirenti ciz ve PNG olarak kaydet."""
    models = load_models(f'{worlds}/maze_{maze}.sdf')
    info = read_info(f'{worlds}/maze_{maze}.info')
    fig, ax = plt.subplots(figsize=(7, 7))
    colors = {'red_target': '#d41414', 'distractor_orange': '#e8720a',
              'distractor_blue': '#1430d4'}
    for nm, cx, cy, sx, sy in models:
        if nm.startswith('wall'):
            ax.add_patch(mpatches.Rectangle((cx - sx / 2, cy - sy / 2), sx, sy,
                                            color='#34506e'))
        elif nm in colors:
            ax.add_patch(mpatches.Rectangle((cx - sx / 2, cy - sy / 2), sx, sy,
                                            color=colors[nm], ec='k', lw=0.5))
    sx, sy = float(info['start_x']), float(info['start_y'])
    ax.plot(sx, sy, marker='*', color='lime', markersize=22, mec='k',
            label='baslangic', zorder=5)
    tx, ty = float(info['target_x']), float(info['target_y'])
    ax.plot(tx, ty, marker='o', color='none', markersize=26, mec='#d41414',
            mew=2.5, label='hedef', zorder=5)
    ax.set_xlim(-0.5, 15.0)
    ax.set_ylim(-0.5, 15.0)
    ax.set_aspect('equal')
    ax.set_title(f'maze_{maze}: baslangic (yildiz) -> kirmizi hedef (halka)\n'
                 f'turuncu/mavi = celdirici')
    ax.set_xlabel('x [m]')
    ax.set_ylabel('y [m]')
    ax.grid(True, ls=':', alpha=0.4)
    ax.legend(loc='upper right', fontsize=9)
    out = f'{out_dir}/maze_{maze}_genel.png'
    fig.savefig(out, dpi=110, bbox_inches='tight')
    plt.close(fig)
    print(f'yazildi: {out}')


def main():
    """Her iki labirentin figurunu uret."""
    worlds = sys.argv[1] if len(sys.argv) > 1 else 'worlds'
    out_dir = sys.argv[2] if len(sys.argv) > 2 else 'docs/img'
    import os
    os.makedirs(out_dir, exist_ok=True)
    for maze in ('a', 'b'):
        draw(maze, worlds, out_dir)


if __name__ == '__main__':
    main()
