"""步骤 09。BGR 图像中的单个红/蓝目标，掩膜始终与原图逐像素对齐。"""
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np

from pick_geometry import red


def color_mask(image, color):
    if color == 'red':
        return red(image)
    if color == 'blue':
        b, g, r = cv2.split(image.astype(np.float32))
        return (b > 65) & (b > 1.4*g) & (b > 1.55*r)
    raise ValueError('未知颜色')


@dataclass
class Target:
    mask: np.ndarray
    uv: tuple
    confidence: float | None


def color_instances(pixels):
    contours, _ = cv2.findContours(pixels.astype('uint8'), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    for contour in contours:
        area = cv2.contourArea(contour)
        # 排除细线、狭长印花和凹陷区域，允许方形和圆形。
        if area < 800 or area < .88 * cv2.contourArea(cv2.convexHull(contour)):
            continue
        w, h = cv2.minAreaRect(contour)[1]
        if min(w, h) < .6 * max(w, h):
            continue
        mask = np.zeros_like(pixels, dtype='uint8')
        cv2.drawContours(mask, [contour], 0, 1, -1)
        yield mask.astype(bool) & pixels, None


class YoloSegmenter:
    def __init__(self, weights, label, conf):
        path = Path(weights)
        if not path.is_file() or path.suffix != '.pt':
            raise ValueError(f'需要本地 YOLO 分割权重 .pt 文件：{path}')
        if not 0 < conf <= 1:
            raise ValueError('置信度阈值须在 (0, 1] 内')
        from ultralytics import YOLO

        self.model = YOLO(str(path))
        if self.model.task != 'segment':
            raise ValueError('模型必须是 YOLO 实例分割模型')
        names = self.model.names
        self.classes = [i for i, name in names.items() if name == label]
        if not self.classes:
            raise ValueError(f'模型没有类别 {label}，可用类别为 {list(names.values())}')
        self.conf = conf

    def instances(self, image):
        result, = self.model.predict(image, conf=self.conf, classes=self.classes, device='cpu',
                                     imgsz=384, retina_masks=True, verbose=False)
        if result.masks is None:
            return
        masks = result.masks.data.cpu().numpy()
        if masks.shape[1:] != image.shape[:2]:
            raise ValueError('YOLO 掩膜与彩色图没有对齐')
        for mask, score in zip(masks, result.boxes.conf.tolist(), strict=True):
            yield mask > .5, score


def segment(image, color, yolo=None):
    pixels = color_mask(image, color)
    instances = color_instances(pixels) if yolo is None else yolo.instances(image)
    targets = []
    for mask, score in instances:
        # YOLO 仅用颜色选择实例，保留模型原始掩膜用于定位。
        v, u = np.nonzero(mask)
        if u.size < 800 or (yolo is not None and pixels[v, u].mean() < .55):
            continue
        if mask[:2].any() or mask[-2:].any() or mask[:, :2].any() or mask[:, -2:].any():
            continue
        x, y = int(round(u.mean())), int(round(v.mean()))
        if not mask[y-2:y+3, x-2:x+3].all():
            continue
        targets.append(Target(mask, (x, y), score))
    if not targets:
        raise ValueError('没有完整可见且中心有效的指定颜色目标')
    if len(targets) != 1:
        raise ValueError('存在多个同色目标')
    return targets[0]
