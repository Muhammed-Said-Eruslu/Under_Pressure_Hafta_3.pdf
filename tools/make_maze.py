#!/usr/bin/env python3
"""
Labirent SDF ureteci (up_week3).

Iki farkli labirent (maze_a, maze_b) uretir. Her biri:
  - DFS (recursive backtracker) ile uretilen mukemmel labirent (bol cikmaz sokak),
  - uzerine 1-2 ekstra gecis acilarak olusturulan en az bir DONGU,
  - tamamen kapali dis sinir (arac ic baslangic hucresinde dogar),
  - baslangictan hedefe en kisa yol >= MIN_PATH_M ve >= MIN_TURNS donus,
  - hedef baslangic hucresinden ve ilk kamera gorus hattindan GORUNMEZ,
  - biri kirmiziya yakin, kesif yolunda gorulen iki celdirici.

Uretici, SAG-EL DUVAR TAKIBI algoritmasini grid uzerinde simule ederek gercek
kesif dugumunun hedefe ulasacagini dogrular; aksi halde o tohumu/konfigurasyonu
eler. Boylece labirent gercekten cozulebilir olur. Labirent duzeni algoritmaya
GOMULU DEGILDIR; yalnizca dunya geometrisini tanimlar.

Kullanim:  python3 make_maze.py <cikti_dizini>
"""
import random
import sys

# --- Olculer (metre) ---
N = 8                 # hucre sayisi (kenar)
C = 1.8               # hucre boyu -> ic alan N*C = 14.4 m (>= 12), koridor ~1.65 m
T = 0.15              # duvar kalinligi
H = 0.6               # duvar yuksekligi (kamera ~0.20 m, lidar ~0.25 m -> tamamen kapatir)
MIN_PATH_M = 15.5     # en kisa yol en az (> 15 istege gore)
MAX_PATH_M = 27.0     # cok buyuk olmasin (10 dk sim siniri + ayar kolayligi)
MIN_TURNS = 4
MIN_DEADENDS = 2

DIRS = {'N': (0, 1), 'E': (1, 0), 'S': (0, -1), 'W': (-1, 0)}
OPP = {'N': 'S', 'S': 'N', 'E': 'W', 'W': 'E'}
RIGHT = {'N': 'E', 'E': 'S', 'S': 'W', 'W': 'N'}
LEFT = {v: k for k, v in RIGHT.items()}


def in_grid(c, r):
    return 0 <= c < N and 0 <= r < N


def carve(seed):
    """DFS mukemmel labirent: open[(cell,dir)] = komsuya gecis var mi."""
    rng = random.Random(seed)
    openset = set()               # frozenset({cellA, cellB}) -> gecis acik
    visited = set()
    stack = [(0, 0)]
    visited.add((0, 0))
    while stack:
        c, r = stack[-1]
        nbrs = []
        for d, (dc, dr) in DIRS.items():
            nc, nr = c + dc, r + dr
            if in_grid(nc, nr) and (nc, nr) not in visited:
                nbrs.append((d, nc, nr))
        if not nbrs:
            stack.pop()
            continue
        d, nc, nr = rng.choice(nbrs)
        openset.add(frozenset({(c, r), (nc, nr)}))
        visited.add((nc, nr))
        stack.append((nc, nr))
    return openset, rng


def add_loops(openset, rng, count):
    """Birbirine komsu ama arasinda duvar olan hucrelerden gecis acarak dongu yarat."""
    candidates = []
    for c in range(N):
        for r in range(N):
            for d, (dc, dr) in (('E', (1, 0)), ('N', (0, 1))):
                nc, nr = c + dc, r + dr
                if in_grid(nc, nr) and frozenset({(c, r), (nc, nr)}) not in openset:
                    candidates.append(frozenset({(c, r), (nc, nr)}))
    rng.shuffle(candidates)
    added = []
    for e in candidates[:count]:
        openset.add(e)
        added.append(e)
    return added


def neighbors_open(cell, openset):
    c, r = cell
    out = []
    for d, (dc, dr) in DIRS.items():
        nc, nr = c + dc, r + dr
        if in_grid(nc, nr) and frozenset({cell, (nc, nr)}) in openset:
            out.append((d, (nc, nr)))
    return out


def bfs(openset, start):
    """En kisa (hucre) mesafe + ebeveyn agaci."""
    dist = {start: 0}
    parent = {start: None}
    q = [start]
    i = 0
    while i < len(q):
        cur = q[i]
        i += 1
        for d, nb in neighbors_open(cur, openset):
            if nb not in dist:
                dist[nb] = dist[cur] + 1
                parent[nb] = cur
                q.append(nb)
    return dist, parent


def path_to(parent, target):
    path = []
    cur = target
    while cur is not None:
        path.append(cur)
        cur = parent[cur]
    return path[::-1]


def count_turns(path):
    if len(path) < 3:
        return 0
    turns = 0
    for i in range(1, len(path) - 1):
        a = (path[i][0] - path[i - 1][0], path[i][1] - path[i - 1][1])
        b = (path[i + 1][0] - path[i][0], path[i + 1][1] - path[i][1])
        if a != b:
            turns += 1
    return turns


def dead_ends(openset):
    return [(c, r) for c in range(N) for r in range(N)
            if len(neighbors_open((c, r), openset)) == 1]


def junctions(openset):
    return [(c, r) for c in range(N) for r in range(N)
            if len(neighbors_open((c, r), openset)) >= 3]


def wall_follow(openset, start, start_heading, target, max_steps=800):
    """Sag-el duvar takibini grid uzerinde simule et (ziyaret + ulasildi mi)."""
    cell = start
    heading = start_heading
    visited = [cell]
    for _ in range(max_steps):
        if cell == target:
            return True, visited
        for h in (RIGHT[heading], heading, LEFT[heading], OPP[heading]):
            dc, dr = DIRS[h]
            nc, nr = cell[0] + dc, cell[1] + dr
            if in_grid(nc, nr) and frozenset({cell, (nc, nr)}) in openset:
                heading = h
                cell = (nc, nr)
                visited.append(cell)
                break
    return cell == target, visited


def seg_intersect(p, p2, q, q2):
    """p-p2 ile q-q2 dogru parcalari kesisiyor mu."""
    def ccw(a, b, c):
        return (c[1] - a[1]) * (b[0] - a[0]) - (b[1] - a[1]) * (c[0] - a[0])
    d1 = ccw(q, q2, p)
    d2 = ccw(q, q2, p2)
    d3 = ccw(p, p2, q)
    d4 = ccw(p, p2, q2)
    return ((d1 > 0) != (d2 > 0)) and ((d3 > 0) != (d4 > 0))


def wall_segments(openset):
    """
    Duvarlari merkez cizgileri olarak uret (tamamen kapali dis sinir + ic).

    Dis sinir TAMAMEN kapalidir: arac ic baslangic hucresinde (guneybati kose)
    dogar, acik bir giris boslugu YOKTUR. Boylece gercek lidar algisi, ureticinin
    sag-el dogrulamasinin kullandigi izgara modeliyle (izgara-disi = duvar)
    birebir ortusur; sag-el takipci labirentten disari cikamaz.
    """
    segs = []
    # Ic duvarlar: komsu hucreler arasinda gecis yoksa ortak kenara duvar
    for c in range(N):
        for r in range(N):
            # dogu komsu
            if c + 1 < N and frozenset({(c, r), (c + 1, r)}) not in openset:
                x = (c + 1) * C
                segs.append((x, r * C, x, (r + 1) * C))
            # kuzey komsu
            if r + 1 < N and frozenset({(c, r), (c, r + 1)}) not in openset:
                y = (r + 1) * C
                segs.append((c * C, y, (c + 1) * C, y))
    # Dis sinir (dort kenar da tam kapali)
    L = N * C
    for c in range(N):          # guney (y=0)
        segs.append((c * C, 0, (c + 1) * C, 0))
    for c in range(N):          # kuzey
        segs.append((c * C, L, (c + 1) * C, L))
    for r in range(N):          # bati
        segs.append((0, r * C, 0, (r + 1) * C))
    for r in range(N):          # dogu
        segs.append((L, r * C, L, (r + 1) * C))
    return merge_segments(segs)


def merge_segments(segs):
    """Es dogrultulu bitisik parcalari tek uzun parcaya birlestir (daha az model)."""
    horiz = {}
    vert = {}
    for x1, y1, x2, y2 in segs:
        if abs(y1 - y2) < 1e-6:   # yatay
            horiz.setdefault(round(y1, 3), []).append((min(x1, x2), max(x1, x2)))
        else:                     # dikey
            vert.setdefault(round(x1, 3), []).append((min(y1, y2), max(y1, y2)))
    out = []
    for y, spans in horiz.items():
        for a, b in _merge_spans(spans):
            out.append(('H', a, b, y))
    for x, spans in vert.items():
        for a, b in _merge_spans(spans):
            out.append(('V', a, b, x))
    return out


def _merge_spans(spans):
    spans = sorted(spans)
    merged = [list(spans[0])]
    for a, b in spans[1:]:
        if a <= merged[-1][1] + 1e-6:
            merged[-1][1] = max(merged[-1][1], b)
        else:
            merged.append([a, b])
    return merged


def cell_center(cell):
    return ((cell[0] + 0.5) * C, (cell[1] + 0.5) * C)


def full_traversal(openset, start, heading, max_steps=1500):
    """Hedefsiz tam sag-el gezinti: her hucrenin ILK ziyaret adimini dondur."""
    _, visited = wall_follow(openset, start, heading, (-1, -1), max_steps)
    first = {}
    for idx, cell in enumerate(visited):
        if cell not in first:
            first[cell] = idx
    return first


def choose_target(openset, start, heading):
    """Kisitlari saglayan, takipcinin en erken ulastigi hedef hucreyi sec."""
    dist, parent = bfs(openset, start)
    first = full_traversal(openset, start, heading)
    cand = []
    for cell, d in dist.items():
        if cell == start or cell not in first:
            continue
        path = path_to(parent, cell)
        length_m = (len(path) - 1) * C
        turns = count_turns(path)
        if MIN_PATH_M <= length_m <= MAX_PATH_M and turns >= MIN_TURNS:
            cand.append((first[cell], -length_m, cell, path, length_m, turns))
    if not cand:
        return None
    cand.sort()
    _, _, cell, path, length_m, turns = cand[0]
    return (cell, path, length_m, turns)


def build(seed_start, name):
    """Tum kisitlari saglayan ilk konfigurasyonu bul."""
    for seed in range(seed_start, seed_start + 500):
        openset, rng = carve(seed)
        loops = add_loops(openset, rng, 2)
        start = (0, 0)
        # baslangic yonu: (0,0)'dan acik ilk komsu (tercih N=+y)
        nb = neighbors_open(start, openset)
        if not nb:
            continue
        heading = 'N' if any(d == 'N' for d, _ in nb) else nb[0][0]
        res = choose_target(openset, start, heading)
        if res is None:
            continue
        target, path, length_m, turns = res
        if len(dead_ends(openset)) < MIN_DEADENDS or not junctions(openset):
            continue
        # sag-el takipci hedefe ulasiyor mu?
        reached, visited = wall_follow(openset, start, heading, target)
        if not reached:
            continue
        # hedef baslangictan GORUNMEZ mi (gorus hatti bir duvarla kesilmeli)?
        segs = wall_segments(openset)
        s = cell_center(start)
        tg = cell_center(target)
        blocked = any(_wall_blocks(s, tg, o, a, b, c0) for (o, a, b, c0) in segs)
        if not blocked:
            continue
        # Turuncu celdirici varsayilan kesif yolunda erkenden kameraya girer.
        if len(visited) < 3:
            continue
        near_red = visited[2]
        # digeri: yol uzerinde, baslangica yakin olmayan bir ziyaret hucresi
        others = [v for v in visited if v not in (start, target, near_red)]
        other = others[len(others) // 2] if others else path[len(path) // 2]
        return {
            'seed': seed, 'openset': openset, 'start': start, 'heading': heading,
            'target': target, 'path': path, 'length_m': length_m, 'turns': turns,
            'segs': segs, 'near_red': near_red, 'other': other, 'loops': loops,
            'visited': visited,
        }
    raise RuntimeError(f'{name}: kisitlari saglayan labirent bulunamadi')


def _wall_blocks(s, tg, orient, a, b, coord):
    if orient == 'H':
        w1, w2 = (a, coord), (b, coord)
    else:
        w1, w2 = (coord, a), (coord, b)
    return seg_intersect(s, tg, w1, w2)


# ---------- SDF uretimi ----------

SDF_HEAD = """<?xml version="1.0" ?>
<!-- OTOMATIK URETILDI (tools/make_maze.py). Elle duzenlemeyin. seed={seed} -->
<sdf version="1.8">
  <world name="{world}">
    <physics name="1ms" type="ignored">
      <max_step_size>0.003</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="libignition-gazebo-physics-system.so"
            name="ignition::gazebo::systems::Physics"/>
    <plugin filename="libignition-gazebo-user-commands-system.so"
            name="ignition::gazebo::systems::UserCommands"/>
    <plugin filename="libignition-gazebo-scene-broadcaster-system.so"
            name="ignition::gazebo::systems::SceneBroadcaster"/>
    <plugin filename="libignition-gazebo-sensors-system.so"
            name="ignition::gazebo::systems::Sensors">
      <render_engine>ogre</render_engine>
    </plugin>
    <plugin filename="libignition-gazebo-imu-system.so"
            name="ignition::gazebo::systems::Imu"/>
    <plugin filename="libignition-gazebo-magnetometer-system.so"
            name="ignition::gazebo::systems::Magnetometer"/>
    <plugin filename="libignition-gazebo-contact-system.so"
            name="ignition::gazebo::systems::Contact"/>

    <!-- Dunya manyetik alani +x dogrultusunda (Tesla): manyetometreden mutlak
         yaw = atan2(-my, mx) temiz cikar. -->
    <magnetic_field>2e-05 0 0</magnetic_field>

    <scene>
      <ambient>{amb}</ambient>
      <background>0.05 0.1 0.15 1.0</background>
      <grid>false</grid>
    </scene>

    <!-- Yalniz Gazebo arayuzu: ustten kamera ve WSL'de gorunur aydinlatma.
         Sensorlerin render motoru yukaridaki ogre ayarinda kalir. -->
    <gui fullscreen="0">
      <plugin filename="MinimalScene" name="3D View">
        <gz-gui>
          <property type="bool" key="showTitleBar">false</property>
          <property type="string" key="state">docked</property>
        </gz-gui>
        <engine>ogre2</engine><scene>scene</scene>
        <ambient_light>0.5 0.5 0.5</ambient_light>
        <background_color>0.8 0.8 0.8</background_color>
        <camera_pose>7.2 7.2 11.5 0 1.570796 0</camera_pose>
      </plugin>
      <plugin filename="GzSceneManager" name="Scene Manager">
        <gz-gui>
          <property key="resizable" type="bool">false</property>
          <property key="width" type="double">5</property>
          <property key="height" type="double">5</property>
          <property key="state" type="string">floating</property>
          <property key="showTitleBar" type="bool">false</property>
        </gz-gui>
      </plugin>
    </gui>

    <light type="directional" name="sun">
      <cast_shadows>false</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>{sun_d}</diffuse>
      <specular>{sun_s}</specular>
      <direction>-0.4 0.3 -0.9</direction>
    </light>

    <!-- Zemin: {L} x {L} m deniz tabani -->
    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>{L} {L}</size></plane></geometry>
        </collision>
        <visual name="visual">
          <pose>{half} {half} 0 0 0 0</pose>
          <geometry><plane><normal>0 0 1</normal><size>{L} {L}</size></plane></geometry>
          <material><ambient>0.25 0.27 0.25 1</ambient><diffuse>0.3 0.32 0.3 1</diffuse></material>
        </visual>
      </link>
    </model>
"""

WALL_TMPL = """    <model name="wall_{i}">
      <static>true</static>
      <pose>{cx:.4f} {cy:.4f} {hz:.4f} 0 0 0</pose>
      <link name="link">
        <collision name="collision"><geometry><box>
          <size>{sx:.4f} {sy:.4f} {h:.4f}</size></box></geometry></collision>
        <visual name="visual">
          <geometry><box><size>{sx:.4f} {sy:.4f} {h:.4f}</size></box></geometry>
          <material><ambient>0.20 0.25 0.35 1</ambient>
            <diffuse>0.30 0.38 0.50 1</diffuse></material>
        </visual>
      </link>
    </model>
"""

BOX_TMPL = """    <model name="{mname}">
      <static>true</static>
      <pose>{cx:.4f} {cy:.4f} {cz:.4f} 0 0 0</pose>
      <link name="link">
{collision}
        <visual name="visual">
          <geometry><box><size>{sx} {sy} {sz}</size></box></geometry>
          <material><ambient>{amb}</ambient><diffuse>{dif}</diffuse></material>
        </visual>
      </link>
    </model>
"""


def emit_sdf(m, world, lighting):
    seed = m['seed']
    L = N * C
    amb = '0.35 0.4 0.45 1' if lighting == 'normal' else '0.12 0.14 0.16 1'
    sun_d = '0.9 0.95 1.0 1' if lighting == 'normal' else '0.35 0.4 0.45 1'
    sun_s = '0.2 0.2 0.2 1' if lighting == 'normal' else '0.08 0.08 0.08 1'
    out = [SDF_HEAD.format(seed=seed, world=world, amb=amb, sun_d=sun_d, sun_s=sun_s,
                           L=f'{L:.1f}', half=f'{L/2:.2f}')]
    # duvarlar
    i = 0
    for orient, a, b, coord in m['segs']:
        if orient == 'H':
            cx = (a + b) / 2.0
            cy = coord
            sx = (b - a) + T
            sy = T
        else:
            cx = coord
            cy = (a + b) / 2.0
            sx = T
            sy = (b - a) + T
        out.append(WALL_TMPL.format(i=i, cx=cx, cy=cy, hz=H / 2.0,
                                    sx=sx, sy=sy, h=H))
        i += 1
    # kirmizi hedef: hedef hucre merkezinde, 0.5 m kup
    tx, ty = cell_center(m['target'])
    out.append(BOX_TMPL.format(mname='red_target', cx=tx, cy=ty, cz=0.3,
                               sx=0.5, sy=0.5, sz=0.6,
                               collision='''        <collision name="collision"><geometry><box>
          <size>0.5 0.5 0.6</size></box></geometry></collision>''',
                               amb='0.6 0.03 0.03 1', dif='0.85 0.05 0.05 1'))
    # Celdiriciler gorseldir ve hucre kosesine konur: lidar merkez yolunu kapatmaz.
    # kirmiziya yakin celdirici: turuncu, kesif yolunda
    ox, oy = cell_center(m['near_red'])
    out.append(BOX_TMPL.format(mname='distractor_orange', cx=ox + 0.55,
                               cy=oy + 0.55, cz=0.25,
                               sx=0.4, sy=0.4, sz=0.5,
                               collision='',
                               amb='0.7 0.25 0.02 1', dif='0.9 0.35 0.03 1'))
    # belirgin farkli celdirici: mavi
    bx, by = cell_center(m['other'])
    out.append(BOX_TMPL.format(mname='distractor_blue', cx=bx + 0.55,
                               cy=by + 0.55, cz=0.25,
                               sx=0.4, sy=0.4, sz=0.5,
                               collision='',
                               amb='0.05 0.1 0.6 1', dif='0.08 0.15 0.85 1'))
    out.append('  </world>\n</sdf>\n')
    return ''.join(out)


def ascii_plan(m):
    """README icin ustten gorunus (hucre izgarasi)."""
    openset = m['openset']
    grid = [['#'] * (2 * N + 1) for _ in range(2 * N + 1)]
    for c in range(N):
        for r in range(N):
            grid[2 * r + 1][2 * c + 1] = ' '
            for d, nb in neighbors_open((c, r), openset):
                dc, dr = DIRS[d]
                grid[2 * r + 1 + dr][2 * c + 1 + dc] = ' '

    def put(cell, ch):
        grid[2 * cell[1] + 1][2 * cell[0] + 1] = ch
    put(m['start'], 'S')
    put(m['target'], 'T')
    put(m['near_red'], 'o')
    put(m['other'], 'x')
    lines = [''.join(row) for row in grid]
    return '\n'.join(reversed(lines))   # y yukari


def main():
    out_dir = sys.argv[1] if len(sys.argv) > 1 else '.'
    specs = [('maze_a', 'up_maze_a', 1), ('maze_b', 'up_maze_b', 137)]
    report = []
    for fname, world, seed0 in specs:
        m = build(seed0, fname)
        for lighting in ('normal',):   # dim launch'ta uretilir; dosya normal
            sdf = emit_sdf(m, world, lighting)
        path = f'{out_dir}/{fname}.sdf'
        with open(path, 'w') as f:
            f.write(sdf)
        sx, sy = cell_center(m['start'])
        tx, ty = cell_center(m['target'])
        yaw_map = {'N': 1.5708, 'E': 0.0, 'S': -1.5708, 'W': 3.14159}
        with open(f'{out_dir}/{fname}.info', 'w') as f:
            f.write(f'world: {world}\n')
            f.write(f'start_x: {sx:.3f}\nstart_y: {sy:.3f}\n')
            f.write(f'start_yaw: {yaw_map[m["heading"]]:.4f}\n')
            f.write(f'target_x: {tx:.3f}\ntarget_y: {ty:.3f}\n')
        report.append(
            f"=== {fname} (seed={m['seed']}, world={world}) ===\n"
            f"  en kisa yol: {m['length_m']:.1f} m, donus: {m['turns']}, "
            f"cikmaz: {len(dead_ends(m['openset']))}, "
            f"ayrim: {len(junctions(m['openset']))}, dongu eklendi: {len(m['loops'])}\n"
            f"  baslangic hucre {m['start']} -> dunya ({sx:.2f},{sy:.2f}) yon {m['heading']}\n"
            f"  hedef hucre {m['target']} -> dunya ({tx:.2f},{ty:.2f})\n"
            f"  sag-el takipci hedefe ulasti: EVET ({len(m['visited'])} adim)\n"
            f"  hedef baslangictan gorunur: HAYIR (duvarla kesildi)\n"
            f"  yazildi: {path}\n"
            + ascii_plan(m) + "\n"
        )
    print('\n'.join(report))


if __name__ == '__main__':
    main()
