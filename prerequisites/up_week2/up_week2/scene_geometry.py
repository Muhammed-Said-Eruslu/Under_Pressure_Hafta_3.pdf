"""
Değerlendirme için sahne geometrisi (ROS'tan bağımsız).

- SDF dünyasından kamera ve nesne bilgilerini okur (tek doğruluk kaynağı:
  dünya dosyası; konumlar elle kopyalanmaz).
- İğne deliği (pinhole) kamera modeliyle 3B noktayı piksele izdüşürür.
- Hedefin görünürlüğünü hesaplar: kadraj içinde mi, kamera ile arasında
  bir nesne var mı?

Gazebo kamera kuralı: kamera kendi +x ekseni boyunca bakar; görüntüde
sağ = kameranın -y'si, aşağı = kameranın -z'si.
"""

from dataclasses import dataclass
import math
import xml.etree.ElementTree as ET

import numpy as np


def rpy_to_matrix(roll, pitch, yaw):
    """SDF poz açılarından (sabit eksen X-Y-Z) dönüş matrisi: R = Rz * Ry * Rx."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx


def _pose(element):
    text = element.findtext('pose', default='0 0 0 0 0 0')
    return [float(v) for v in text.split()]


@dataclass
class Box:
    """Eksen hizalı kutu (AABB): merkez ve yarı boyutlar, metre."""

    name: str
    center: np.ndarray
    half: np.ndarray
    static: bool

    def corners(self, center=None):
        c = self.center if center is None else np.asarray(center, dtype=float)
        signs = np.array([[sx, sy, sz] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)])
        return c + signs * self.half

    def grid(self, center=None, n=3):
        """Kutu üzerinde n x n x n örnek nokta (köşeler ve aradaki noktalar)."""
        c = self.center if center is None else np.asarray(center, dtype=float)
        steps = np.linspace(-1.0, 1.0, n)
        pts = np.array([[a, b, d] for a in steps for b in steps for d in steps])
        return c + pts * self.half


class Camera:
    """İğne deliği kamera: dünya noktası -> (u, v) piksel."""

    def __init__(self, pose, hfov, width, height):
        self.position = np.array(pose[:3], dtype=float)
        self.rotation = rpy_to_matrix(*pose[3:6])
        self.width, self.height = width, height
        self.f = (width / 2.0) / math.tan(hfov / 2.0)   # odak uzaklığı (piksel)

    def project(self, points):
        """Nx3 dünya noktaları -> (Nx2 piksel, N ileri mesafe)."""
        local = (np.atleast_2d(points) - self.position) @ self.rotation  # R^T (p - t)
        forward, left, up = local[:, 0], local[:, 1], local[:, 2]
        safe = np.where(forward > 1e-6, forward, np.nan)
        u = self.width / 2.0 - self.f * left / safe
        v = self.height / 2.0 - self.f * up / safe
        return np.stack([u, v], axis=1), forward

    def projected_bbox(self, corners):
        """Köşelerin izdüşümünü saran kutu: (u_min, v_min, u_max, v_max)."""
        uv, _ = self.project(corners)
        return (np.nanmin(uv[:, 0]), np.nanmin(uv[:, 1]),
                np.nanmax(uv[:, 0]), np.nanmax(uv[:, 1]))


def segment_hits_box(start, end, box):
    """Doğru parçası (start -> end) kutuyu kesiyor mu? (slab yöntemi)."""
    direction = end - start
    t_min, t_max = 0.0, 1.0
    lo, hi = box.center - box.half, box.center + box.half
    for i in range(3):
        if abs(direction[i]) < 1e-12:
            if start[i] < lo[i] or start[i] > hi[i]:
                return False
            continue
        t1 = (lo[i] - start[i]) / direction[i]
        t2 = (hi[i] - start[i]) / direction[i]
        t_min = max(t_min, min(t1, t2))
        t_max = min(t_max, max(t1, t2))
        if t_min > t_max:
            return False
    return t_max > 0.0 and t_min < 1.0


class Scene:
    """SDF dünyasından kamera + kutu listesi."""

    def __init__(self, sdf_path, camera_model='static_camera_model', target_model='red_target'):
        world = ET.parse(sdf_path).getroot().find('world')
        self.boxes = {}
        self.camera = None
        for model in world.findall('model'):
            name = model.get('name')
            pose = _pose(model)
            static = model.findtext('static', default='false').strip() == 'true'
            if name == camera_model:
                sensor = model.find(".//sensor[@type='camera']")
                cam = sensor.find('camera')
                self.camera = Camera(
                    pose, float(cam.findtext('horizontal_fov')),
                    int(cam.findtext('image/width')), int(cam.findtext('image/height')))
                continue
            geometry = model.find('link/visual/geometry')
            half = self._half_extents(geometry)
            if half is not None:
                self.boxes[name] = Box(name, np.array(pose[:3]), half, static)
        if self.camera is None:
            raise ValueError(f'{camera_model} bulunamadi')
        self.target = self.boxes[target_model]
        # Görüşü kapatabilecek nesneler: hedef hariç tüm sabit nesneler
        self.occluders = [b for n, b in self.boxes.items() if b.static and n != target_model]

    @staticmethod
    def _half_extents(geometry):
        if geometry is None:
            return None
        if geometry.find('box') is not None:
            return np.array([float(v) for v in geometry.findtext('box/size').split()]) / 2.0
        if geometry.find('sphere') is not None:
            r = float(geometry.findtext('sphere/radius'))
            return np.array([r, r, r])
        if geometry.find('cylinder') is not None:
            r = float(geometry.findtext('cylinder/radius'))
            return np.array([r, r, float(geometry.findtext('cylinder/length')) / 2.0])
        return None  # düzlem (zemin) vb. görüşü kapatmaz

    def target_reference(self, target_center):
        """
        Hedef verilen konumdayken beklenen kutuyu ve görünürlüğü hesaplar.

          bbox      : köşelerin izdüşümünü saran kutu (beklenen sınırlayıcı kutu)
          visible   : örnek noktaların görünen oranı (0..1)
        Bir nokta, kadraj içindeyse ve kameraya giden doğru üzerinde
        başka bir sabit nesne yoksa görünür sayılır.
        """
        cam = self.camera
        bbox = cam.projected_bbox(self.target.corners(target_center))
        samples = self.target.grid(target_center)
        uv, forward = cam.project(samples)
        visible = 0
        for p, (u, v), fwd in zip(samples, uv, forward):
            if not (fwd > 0 and 0 <= u < cam.width and 0 <= v < cam.height):
                continue
            if any(segment_hits_box(cam.position, p, b) for b in self.occluders):
                continue
            visible += 1
        return bbox, visible / len(samples)
