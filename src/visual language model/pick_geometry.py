"""D435i 腕部相机。基座坐标和高度用毫米，姿态矩阵的平移用米。"""
from dataclasses import dataclass

import cv2
import numpy as np
from scipy.optimize import least_squares


# 同一副夹指和直立圆柱。调低此值会加深夹取，不改变其他位置。
GRASP_HEIGHT_MM = 13.0
MIN_HEIGHT_MM = 10.0


def red(image):
    b, g, r = cv2.split(image.astype(np.float32))
    return (r > 65) & (r > 1.65*g) & (r > 1.55*b)


def silhouette(image):
    """近距离深度缺失时，跟踪夹指旁的红色区域，忽略垫面印花的窄边。"""
    region = red(image[145:, 400:]).astype('uint8')
    contours, _ = cv2.findContours(region, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        raise ValueError('夹指旁未见圆柱')
    contour = max(contours, key=cv2.contourArea)
    fill = np.zeros_like(region)
    cv2.drawContours(fill, [contour], 0, 1, -1)
    rows = np.flatnonzero(fill.sum(axis=1) >= 40)
    if not rows.size:
        raise ValueError('未见稳定的圆柱轮廓')
    return cv2.boundingRect(contour)[0]+400, int(rows[0])+145, cv2.contourArea(contour)


def at_height(origin, normal, offset, height):
    """沿局部支撑面法线调高，保留夹指与目标间的横向偏置。"""
    return origin + offset + normal*(height - normal @ offset)


def pick_points(top, height, rotation, normal):
    floor = top - height*normal
    offset = rotation @ np.array([3., -17.5, 6.5])
    # 四个高度各自相对支撑面，调深夹取不会降低接近点和抬升点。
    points = [at_height(floor, normal, offset, h)
              for h in (40., GRASP_HEIGHT_MM, 28., 105.)]
    return floor, *points


@dataclass(frozen=True)
class Move:
    name: str
    position: np.ndarray
    base: np.ndarray
    minimum: float


def pregrasp(top, rotation, normal):
    return Move('pre', top+84*normal-rotation @ [-4., 15., 0.], top-20*normal, 75)


def grasp_moves(top, height, rotation, normal):
    floor, near, pick, proof, high = pick_points(top, height, rotation, normal)
    return (Move('near', near, floor, 32), Move('pick', pick, floor, MIN_HEIGHT_MM),
            Move('proof_lift', proof, floor, 9), Move('clear', high, floor, 15))


def transfer(ring, rotation, normal):
    return Move('transfer', ring+106*normal-rotation @ [-1., 16., 0.], ring, 67)


def place_moves(centre, rotation, normal):
    place = at_height(centre, normal, rotation @ [6., -18., 0.], 29.)
    return Move('lower', place, centre, 24), Move('withdraw', place+80*normal, centre, 21)


class View:
    def __init__(self, image, depth, k, transform):
        self.image = image
        self.k = k
        self.origin = transform[:3, 3]*1000
        self.rotation = transform[:3, :3]
        self.v, self.u = np.indices(depth.shape)
        pixels = np.stack([self.u, self.v, np.ones_like(depth)], axis=2)
        self.rays = pixels @ np.linalg.inv(k).T @ self.rotation.T
        self.cloud = self.origin + self.rays*depth[:, :, None]
        self.gray = cv2.GaussianBlur(cv2.cvtColor(image, cv2.COLOR_BGR2GRAY), (5, 5), 1)

    def desk(self):
        """从画面左侧裸桌面拟合支撑平面。"""
        surface = self.cloud[15:310, 122:294].reshape(-1, 3)
        distance = np.linalg.norm(surface-self.origin, axis=1)
        surface = surface[(distance > 100) & (distance < 450)]
        for _ in range(3):
            if len(surface) < 15000:
                raise ValueError('裸桌面深度不足')
            base = surface.mean(axis=0)
            normal = np.linalg.eigh(np.cov(surface.T))[1][:, 0]
            if normal[2] < 0:
                normal = -normal
            surface = surface[abs((surface-base) @ normal) < 2]
        if normal[2] < .98 or len(surface) < 15000:
            raise ValueError('桌面法线或拟合范围异常')
        return base, normal

    def locate(self, rotation, mask=None):
        """从同一帧定位两个目标。观察位画面左侧须有裸桌面。"""
        if self.image.shape[:2] != (480, 640) or rotation[2, 2] > -.97:
            raise ValueError('请使用 640×480 的俯视观察位')
        base, normal = self.desk()
        pixels = self.red_pixels(mask)
        distance = cv2.distanceTransform(pixels.astype('uint8'), cv2.DIST_L2, 5)
        _, radius, _, (x, y) = cv2.minMaxLoc(distance)
        if radius < 20 or radius >= min(x, y, 639-x, 479-y):
            raise ValueError('需要完整可见的红色顶面')
        seed = np.median(self.cloud[y-2:y+3, x-2:x+3], axis=(0, 1))
        top, height = self._fit_cylinder(seed, normal, rotation, pixels)
        circles = cv2.HoughCircles(self.gray, cv2.HOUGH_GRADIENT, 1.25, 90,
                                    param1=45, param2=65, minRadius=68, maxRadius=168)
        if circles is None:
            raise ValueError('未见胶带圈')
        u, v = np.rint(circles[0, 0, :2]).astype(int)
        ray = self.rays[v, u]
        guess = self.origin + ray*((normal @ (base-self.origin)+21)/(normal @ ray))
        ring = self.ring(guess-21*normal, normal)
        if np.linalg.norm(top-height*normal-ring) < 75:
            raise ValueError('圆柱和圈沿间距不足')
        return normal, top, ring

    def red_pixels(self, mask):
        pixels = red(self.image)
        return pixels if mask is None else pixels & mask

    def pregrasp_cylinder(self, expected, normal, rotation, mask):
        """YOLO 复测时以独立测得的裸桌面为高度基准，保留原平面内位置。"""
        if mask is None:
            return self.cylinder(expected, normal, rotation)
        base, local = self.desk()
        height = (expected-base) @ local
        if height <= 0:
            raise ValueError('预计顶面低于当前桌面')
        # 只允许抬高搜索中心，不因换参考面向下扩大搜索范围。
        shift = max(0., (20.-height) / (normal @ local))
        return self.cylinder(expected+shift*normal, normal, rotation, mask)

    def cylinder(self, expected, normal, rotation, mask=None):
        return self._fit_cylinder(expected, normal, rotation, self.red_pixels(mask))

    def _fit_cylinder(self, expected, normal, rotation, pixels):
        delta = self.cloud-expected
        z = delta @ normal
        radius = np.linalg.norm(delta, axis=2)
        support = (radius > 35) & (radius < 62) & (abs(z+20) < 6)
        face = pixels & (radius < 33) & (abs(z) < 8)
        if face.sum() < 800 or support.sum() < 600:
            raise ValueError('缺少圆柱顶面或支撑面')
        dz = np.median(z[face])
        height = dz-np.median(z[support])
        low, high = np.percentile(delta[face] @ rotation[:, :2], [.3, 99.7], axis=0)
        if not (np.all((high-low > 24) & (high-low < 41)) and 16 < height < 25):
            raise ValueError('顶面直径或高度异常')
        offset = rotation[:, :2] @ ((high+low)/2)
        centre = at_height(expected, normal, offset, dz)
        if np.linalg.norm(centre-expected) > 10:
            raise ValueError('目标位置变化')
        return centre, height

    def ring(self, expected, normal):
        """将圈沿投影到距桌面 21 mm 的平面，拟合约 80 mm 的内孔。"""
        ref = self.k @ self.rotation.T @ (expected+21*normal-self.origin)
        cx, cy = ref[:2]/ref[2]
        x, y = self.u-cx, self.v-cy
        rho = np.hypot(x, y)
        dx = cv2.Sobel(self.gray, cv2.CV_32F, 1, 0)
        dy = cv2.Sobel(self.gray, cv2.CV_32F, 0, 1)
        mag = (dx*x+dy*y)/(1+rho)
        edge = ((mag > 45) & (abs(rho-40*self.k[0, 0]/ref[2]) < 42)
                & (self.v < 304) & (cv2.Canny(self.gray, 35, 70) > 0))
        dz = (self.cloud[20:295, 65:255]-expected) @ normal
        desk = dz[abs(dz) < 14]
        if desk.size < 15000 or edge.sum() < 170:
            raise ValueError('圈沿或桌面不足')
        base = expected + normal*np.median(desk)
        rays = self.rays[edge]
        points = self.origin + rays*((normal @ (base-self.origin)+21)/(rays @ normal))[:, None]

        def error(a):
            return np.r_[np.linalg.norm(points-a[:3], axis=1)-a[3], 20*(normal @ (a[:3]-base)-21)]

        fit = least_squares(error, np.r_[base+21*normal, 40], loss='soft_l1', f_scale=.6)
        points = points[abs(fit.fun[:-1]) < 1.5]
        fit = least_squares(error, fit.x, loss='soft_l1', f_scale=.4)
        centre = fit.x[:3]-21*normal
        if not (len(points) > 200 and 36 < fit.x[3] < 44 and np.linalg.norm(centre-expected) < 16):
            raise ValueError('圈口不匹配')
        return centre
