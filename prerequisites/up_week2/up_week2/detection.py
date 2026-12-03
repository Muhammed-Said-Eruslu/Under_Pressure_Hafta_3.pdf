"""
Renk tabanlı hedef tespitinin ROS'tan bağımsız çekirdeği.

Bu dosyada ROS yok: yalnızca OpenCV/numpy. Böylece algoritma birim
testlerle (test/test_detection.py) simülasyon açmadan denenebilir.

Tespit hattı (her kare için):
  1. BGR -> HSV dönüşümü. HSV'de renk tonu (H) ışık şiddetinden (V)
     ayrıdır; loş ışıkta V düşer ama H neredeyse aynı kalır.
  2. Eşikleme: H, S, V alt/üst sınırları içindeki pikseller beyaz (255).
     Kırmızı, H ölçeğinin iki ucundadır (0 ve 179 komşudur). Bu yüzden
     alt H > üst H verilirse aralık "sarmal" kabul edilir:
     [alt_H, 179] U [0, üst_H].
  3. Morfoloji: açma (opening) tek tük gürültü piksellerini siler,
     kapama (closing) hedef içindeki küçük delikleri doldurur.
  4. Kontur bulma: maskedeki her bağlı beyaz bölgenin dış sınırı.
  5. Alan eşiği: min_area'dan küçük bölgeler atılır.
  6. Kalan adaylar alanına göre büyükten küçüğe sıralanır;
     en büyüğü "hedef" kabul edilir.
"""

from dataclasses import dataclass

import cv2
import numpy as np

H_MAX = 179  # OpenCV 8 bit HSV'de H, 0-179 aralığındadır (derece / 2)


@dataclass
class Candidate:
    """Bir renk bölgesi: sınırlayıcı kutu (piksel) ve alan (piksel^2)."""

    cx: float      # kutu merkezi x (sağa pozitif)
    cy: float      # kutu merkezi y (aşağı pozitif)
    width: float   # kutu genişliği
    height: float  # kutu yüksekliği
    area: float    # kontur alanı


def make_mask(hsv, lower, upper):
    """
    HSV görüntüden ikili maske üretir.

    lower, upper: [H, S, V]. lower[0] > upper[0] ise H aralığı 179'dan
    0'a sarar (kırmızı için). Ör. lower=[170, ...], upper=[8, ...]
    -> H in [170, 179] veya [0, 8].
    """
    lo = np.array(lower, dtype=np.uint8)
    hi = np.array(upper, dtype=np.uint8)
    if lo[0] <= hi[0]:
        return cv2.inRange(hsv, lo, hi)
    # Sarmal aralık: iki ayrı aralığın birleşimi
    mask_top = cv2.inRange(hsv, lo, np.array([H_MAX, hi[1], hi[2]], dtype=np.uint8))
    mask_bottom = cv2.inRange(hsv, np.array([0, lo[1], lo[2]], dtype=np.uint8), hi)
    return cv2.bitwise_or(mask_top, mask_bottom)


def clean_mask(mask, kernel_size):
    """Açma + kapama. kernel_size <= 1 ise maske değişmeden döner."""
    if kernel_size <= 1:
        return mask
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (kernel_size, kernel_size))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    return cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)


def find_candidates(bgr, lower, upper, min_area, kernel_size):
    """
    BGR görüntüdeki renk adaylarını bulur.

    Dönüş: (adaylar, maske). Adaylar alanına göre azalan sıradadır.
    """
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    mask = clean_mask(make_mask(hsv, lower, upper), kernel_size)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

    candidates = []
    for contour in contours:
        area = cv2.contourArea(contour)
        if area < min_area:
            continue
        x, y, w, h = cv2.boundingRect(contour)
        candidates.append(Candidate(cx=x + w / 2.0, cy=y + h / 2.0,
                                    width=float(w), height=float(h), area=float(area)))
    candidates.sort(key=lambda c: c.area, reverse=True)
    return candidates, mask


def normalized_offset(candidate, image_width, image_height):
    """
    Hedef merkezinin görüntü merkezine göre konumu.

    x, y in [-1, 1] (x sağa, y aşağı pozitif); z = hedef alanı / görüntü alanı.
    """
    half_w = image_width / 2.0
    half_h = image_height / 2.0
    x = (candidate.cx - half_w) / half_w
    y = (candidate.cy - half_h) / half_h
    z = candidate.area / float(image_width * image_height)
    return x, y, z


class Debouncer:
    """
    Tespit durumunu tek karelik gürültüye karşı kararlı tutar (histerezis).

    - Durum "yok"ken: art arda confirm_frames karede aday görülürse "var" olur.
    - Durum "var"ken: art arda lost_frames karede aday görülmezse "yok" olur.
    confirm_frames >= 2 ve lost_frames >= 2 iken tek bir hatalı kare
    durumu değiştiremez.
    """

    def __init__(self, confirm_frames, lost_frames):
        self.confirm_frames = confirm_frames
        self.lost_frames = lost_frames
        self.state = False
        self.hits = 0    # art arda aday görülen kare sayısı
        self.misses = 0  # art arda aday görülmeyen kare sayısı

    def update(self, seen):
        """Bu karede aday var mı (seen) bilgisiyle durumu günceller ve döndürür."""
        if seen:
            self.hits += 1
            self.misses = 0
        else:
            self.misses += 1
            self.hits = 0

        if not self.state and self.hits >= self.confirm_frames:
            self.state = True
        elif self.state and self.misses >= self.lost_frames:
            self.state = False
        return self.state

    def reset(self):
        """Durumu "yok"a çeker (ör. görüntü akışı kesildiğinde)."""
        self.state = False
        self.hits = 0
        self.misses = 0
