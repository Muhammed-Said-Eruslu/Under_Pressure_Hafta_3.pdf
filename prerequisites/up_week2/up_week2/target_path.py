"""
Hedef yolunun tanımı ve zamana göre konum hesabı (ROS'tan bağımsız).

config/target_path.yaml biçimi:

    loop: true
    waypoints:
      - {name: a, xyz: [x, y, z], move: 0.0, hold: 6.0}
      - {name: b, xyz: [x, y, z], move: 5.0, hold: 3.0}

Her nokta için hedef, bir önceki noktadan buraya 'move' saniyede doğrusal
gider, sonra burada 'hold' saniye bekler. İlk noktanın 'move' değeri
kullanılmaz (hedef orada başlar). loop: true ise yol bitince başa döner;
sıçrama olmasın diye son nokta ilk noktayla aynı olmalıdır.
"""

from dataclasses import dataclass

import yaml


@dataclass
class Segment:
    """Yolun bir parçası: [t_start, t_end) aralığında p0'dan p1'e doğrusal."""

    t_start: float
    t_end: float
    p0: tuple
    p1: tuple
    name: str


class TargetPath:
    """Zaman -> konum fonksiyonu."""

    def __init__(self, waypoints, loop=True):
        if len(waypoints) < 2:
            raise ValueError('Yol en az 2 nokta icermeli')
        self.loop = loop
        self.segments = []
        t = 0.0
        prev = None
        for wp in waypoints:
            p = tuple(float(v) for v in wp['xyz'])
            if len(p) != 3:
                raise ValueError(f'{wp.get("name")}: xyz 3 elemanli olmali')
            move, hold = float(wp.get('move', 0.0)), float(wp.get('hold', 0.0))
            if move < 0 or hold < 0:
                raise ValueError(f'{wp.get("name")}: sureler negatif olamaz')
            name = str(wp.get('name', f'nokta_{len(self.segments)}'))
            if prev is not None and move > 0:
                self.segments.append(Segment(t, t + move, prev, p, f'{name} (gidis)'))
                t += move
            if hold > 0:
                self.segments.append(Segment(t, t + hold, p, p, f'{name} (bekleme)'))
                t += hold
            prev = p
        self.duration = t
        if self.duration <= 0:
            raise ValueError('Yolun toplam suresi sifir')
        self.start = tuple(float(v) for v in waypoints[0]['xyz'])
        self.end = prev

    @classmethod
    def from_yaml(cls, path):
        with open(path, encoding='utf-8') as f:
            data = yaml.safe_load(f)
        return cls(data['waypoints'], bool(data.get('loop', True)))

    def at(self, t):
        """Verilen t saniyedeki (x, y, z) konumu ve aşama adını döndürür."""
        if self.loop:
            t = t % self.duration
        else:
            t = min(max(t, 0.0), self.duration - 1e-9)
        for s in self.segments:
            if s.t_start <= t < s.t_end:
                a = (t - s.t_start) / (s.t_end - s.t_start)
                pos = tuple(p0 + a * (p1 - p0) for p0, p1 in zip(s.p0, s.p1))
                return pos, s.name
        last = self.segments[-1]
        return last.p1, last.name
