#!/usr/bin/env python3
"""Check the eight final evaluation files and print the report table."""
import pathlib
import re
import statistics
import sys


LABELS = (
    'a_normal_delivery', 'a_normal_delivery_yaw0',
    'a_dim_delivery', 'a_dim_delivery_yaw0',
    'b_normal_delivery', 'b_normal_delivery_yaw0',
    'b_dim_delivery', 'b_dim_delivery_yaw0',
)


def field(report, name):
    """Read one row of an evaluator Markdown summary."""
    match = re.search(r'^\| ' + re.escape(name) + r' \| ([^|]+) \|',
                      report, flags=re.MULTILINE)
    if match is None:
        raise ValueError(f'Olcut yok: {name}')
    return match.group(1).strip()


def number(value):
    """Read the first numeric value in a metric cell."""
    match = re.search(r'-?\d+(?:\.\d+)?', value)
    if match is None:
        raise ValueError(f'Sayi yok: {value}')
    return float(match.group())


def main():
    root = pathlib.Path(sys.argv[1] if len(sys.argv) > 1 else 'docs/olcum')
    rows = []
    for label in LABELS:
        stem = root / f'eval_{label}'
        for suffix in ('.md', '.csv', '.png', '_err.png'):
            path = pathlib.Path(str(stem) + suffix)
            if not path.is_file() or path.stat().st_size == 0:
                raise FileNotFoundError(path)
        report = pathlib.Path(str(stem) + '.md').read_text()
        pos = field(report, 'Son konum hatasi')
        pct = re.search(r'\((\d+(?:\.\d+)?)%\)', pos)
        if pct is None:
            raise ValueError(f'Son konum yuzdesi yok: {label}')
        rows.append({
            'label': label,
            'success': field(report, 'Gorev basarisi') == 'EVET',
            'time': number(field(report, 'Tamamlanma suresi')),
            'collisions': int(number(field(report, 'Carpisma sayisi'))),
            'path': number(field(report, 'Kat edilen yol')),
            'fused': number(field(report, 'Konum RMSE (fuzyon)')),
            'raw': number(field(report, 'Konum RMSE (ham odometri)')),
            'pos': number(pos),
            'pct': float(pct.group(1)),
            'yaw': number(field(report, 'Son yonelim hatasi')),
            'distance': number(field(report, 'Gorev mesafe hatasi')),
            'center': number(field(report, 'Gorev merkez hatasi (norm x)')),
        })
        # MD yuzdesi bir ondaliga yuvarlanir; <3 kararinda m/m oranini kullan.
        rows[-1]['pct'] = rows[-1]['pos'] / rows[-1]['path'] * 100.0

    print('| Kosu | Basari | Sure s | Temas | Yol m | RMSE F/H m | '
          'Son poz m/% | Yaw derece | Hedef mesafe m / merkez |')
    print('|---|---|---:|---:|---:|---:|---:|---:|---:|')
    for r in rows:
        light = 'normal' if 'normal' in r['label'] else 'dim'
        maze = r['label'][0]
        start = 'yaw0' if r['label'].endswith('yaw0') else 'kuzey'
        print(f'| {maze}/{light}/{start} | {"EVET" if r["success"] else "HAYIR"} '
              f'| {r["time"]:.1f} | {r["collisions"]} | {r["path"]:.2f} '
              f'| {r["fused"]:.3f}/{r["raw"]:.3f} '
              f'| {r["pos"]:.3f} / {r["pct"]:.2f}% | {r["yaw"]:.2f} '
              f'| {r["distance"]:.3f} / {r["center"]:.3f} |')
    successes = sum(r['success'] for r in rows)
    collisions = sum(r['collisions'] for r in rows)
    lower_rmse = sum(r['fused'] < r['raw'] for r in rows)
    low_pos = sum(r['pct'] < 3.0 for r in rows)
    mean_f = statistics.mean(r['fused'] for r in rows)
    mean_r = statistics.mean(r['raw'] for r in rows)
    print(f'\nToplam: {successes}/8 basari (%{successes / 8 * 100:.1f}), '
          f'{collisions} temas, {lower_rmse}/8 RMSE kazanimi, '
          f'{low_pos}/8 son poz <%3; ortalama RMSE {mean_f:.3f}/{mean_r:.3f} m.')


if __name__ == '__main__':
    main()
