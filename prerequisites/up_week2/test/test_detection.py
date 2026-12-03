"""Tespit çekirdeği, yol ve geometri için birim testleri (simülasyon gerekmez)."""

import os

import cv2
import numpy as np
import pytest

from up_week2.detection import Debouncer, find_candidates, make_mask, normalized_offset
from up_week2.red_target_detector import PARAMETERS, validate
from up_week2.scene_geometry import Scene
from up_week2.target_path import TargetPath

LOWER, UPPER = [170, 120, 50], [8, 255, 255]
PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def scene_image():
    """Mavi arka plan + kırmızı kare (hedef) + turuncu kare (çeldirici), BGR."""
    img = np.full((480, 640, 3), (102, 51, 0), np.uint8)      # su rengi arka plan
    cv2.rectangle(img, (100, 200), (159, 259), (0, 0, 200), -1)  # kırmızı, 60x60
    cv2.rectangle(img, (400, 300), (449, 349), (0, 100, 200), -1)  # turuncu
    return img


def test_red_found_orange_rejected():
    cands, _ = find_candidates(scene_image(), LOWER, UPPER, 150, 5)
    assert len(cands) == 1
    c = cands[0]
    assert abs(c.cx - 130) < 1 and abs(c.cy - 230) < 1
    assert c.width == 60 and c.height == 60


def test_rgb_and_bgr_give_same_result():
    """Düğüm rgb8'i BGR'ye çevirir; çevrilmezse kırmızı mavi görünür."""
    bgr = scene_image()
    rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
    fixed = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
    assert len(find_candidates(fixed, LOWER, UPPER, 150, 5)[0]) == 1
    # Kanal sırası yanlış yorumlanırsa hedef kaybolur -> dönüşüm gerçekten gerekli
    assert len(find_candidates(rgb, LOWER, UPPER, 150, 5)[0]) == 0


def test_hue_wraparound():
    hsv = np.array([[[0, 255, 255], [175, 255, 255], [10, 255, 255], [90, 255, 255]]], np.uint8)
    mask = make_mask(hsv, LOWER, UPPER)
    assert mask[0].tolist() == [255, 255, 0, 0]


def test_min_area_and_sorting():
    img = scene_image()
    cv2.rectangle(img, (300, 50), (319, 69), (0, 0, 200), -1)  # 20x20 = 400 px2
    cands, _ = find_candidates(img, LOWER, UPPER, 150, 1)
    assert [round(c.area) for c in cands] == sorted([round(c.area) for c in cands], reverse=True)
    assert len(cands) == 2
    assert len(find_candidates(img, LOWER, UPPER, 1000, 1)[0]) == 1


def test_single_pixel_noise_removed():
    img = np.full((480, 640, 3), (102, 51, 0), np.uint8)
    img[100, 100] = (0, 0, 255)
    assert find_candidates(img, LOWER, UPPER, 0, 5)[0] == []


def test_offset_normalized():
    cands, _ = find_candidates(scene_image(), LOWER, UPPER, 150, 5)
    x, y, z = normalized_offset(cands[0], 640, 480)
    assert x == pytest.approx((130 - 320) / 320)
    assert y == pytest.approx((230 - 240) / 240)
    assert 0 < z < 0.02


def test_debouncer_ignores_single_frame():
    d = Debouncer(confirm_frames=2, lost_frames=2)
    assert [d.update(s) for s in (True, False, True, True)] == [False, False, False, True]
    assert [d.update(s) for s in (False, True, False, False)] == [True, True, True, False]


def test_parameter_validation():
    values = {name: default for name, (default, _) in PARAMETERS.items()}
    assert validate(values)[1] is None
    for name, bad in (('min_area', -1), ('hsv_upper', [200, 255, 255]),
                      ('confirm_frames', 0), ('stream_timeout', 0.0), ('hsv_lower', [0, 0])):
        assert validate({**values, name: bad})[1] is not None


def test_target_path():
    path = TargetPath.from_yaml(os.path.join(PKG, 'config', 'target_path.yaml'))
    assert path.duration == pytest.approx(47.25)
    assert path.at(0.0)[0] == pytest.approx((-2.0, 3.0, 1.4))
    assert path.at(8.5)[0] == pytest.approx((-1.0, 3.0, 1.4))      # 6 s bekleme + 2.5 s yol
    assert path.at(path.duration + 8.5)[0] == pytest.approx((-1.0, 3.0, 1.4))  # tekrar eder
    assert path.start == path.end


def test_sim_clock(monkeypatch):
    """SimClock: seyrek sim zamanı ölçümlerinden tahmin, duraklatma, geri gitmeme."""
    from up_week2 import target_mover
    wall = [100.0]
    monkeypatch.setattr(target_mover.time, 'monotonic', lambda: wall[0])
    ns = target_mover.NS
    clock = target_mover.SimClock(max_gap=1.0)
    assert clock.now_ns() is None                       # henüz ölçüm yok
    clock.update(5 * ns, paused=False, rtf=1.0)
    wall[0] += 0.05
    assert clock.now_ns() == pytest.approx(5.05 * ns)   # 50 ms ileri tahmin
    first = clock.now_ns()
    clock.update(int(5.03 * ns), paused=False, rtf=1.0)  # ölçüm tahminin gerisinde kaldı
    assert clock.now_ns() >= first                      # zaman geri gitmez
    clock.update(6 * ns, paused=True, rtf=1.0)
    wall[0] += 0.5
    assert clock.now_ns() == 6 * ns                     # duraklatılmışken ilerlemez
    wall[0] += 2.0
    assert clock.now_ns() is None                       # Gazebo susarsa hareket durur


def test_projection_matches_simulation():
    """x=-2'deki hedefin beklenen merkezi, simülasyonda ölçülen (134, 250) ile uyumlu."""
    scene = Scene(os.path.join(PKG, 'worlds', 'test_world_w2.sdf'))
    bbox, visible = scene.target_reference((-2.0, 3.0, 1.4))
    assert (bbox[0] + bbox[2]) / 2 == pytest.approx(134, abs=1.5)
    assert (bbox[1] + bbox[3]) / 2 == pytest.approx(250, abs=1.5)
    assert visible == 1.0
    assert scene.target_reference((0.0, 3.0, 1.4))[1] == 0.0    # duvarın arkası
    assert scene.target_reference((4.5, 3.0, 1.4))[1] == 0.0    # kadraj dışı
    assert 0 < scene.target_reference((0.6, 3.0, 1.4))[1] < 1   # kısmen
