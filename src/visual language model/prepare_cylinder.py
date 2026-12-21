"""重建 2026-12-19 圆柱试验的弱标注，仅使用筛选过的 39 组首帧。"""
import argparse
from pathlib import Path

import cv2

from d435i_probe import OUTPUT
from pick_geometry import red


TRAIN = """
135745 140259 141122 141646 142044 142646 143243 150822 151033 151207 151456
151618 151811 151909 152008 152056 152323 152422 152510 152918 153255 153628
154026 154041 155609 160056 160346 160532 160635 160720 160832 161024 161134 161211
""".split()
VAL = ['153850', '154118', '154328', '154447', '154618']
NEGATIVE = {'153628', '153850', '154026', '154041'}


def label(image):
    contours, _ = cv2.findContours(red(image).astype('uint8'), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    polygon = cv2.approxPolyDP(max(contours, key=cv2.contourArea), 1.5, True).reshape(-1, 2)
    normalized = polygon / image.shape[1::-1]
    return '0 ' + ' '.join(f'{v:.6f}' for v in normalized.ravel()) + '\n'


def prepare(dataset):
    sources = {}
    for stamp in TRAIN + VAL:
        base = 'hover_20261219_01/raw' if stamp <= '153628' else 'auto_pick'
        matches = list((OUTPUT/base).glob(f'wrist_20261219_{stamp}_*/color.png'))
        if len(matches) != 1:
            raise ValueError(f'{base} 需要唯一的 {stamp} 采集组')
        sources[stamp] = matches[0]
    dataset.mkdir(parents=True, exist_ok=False)
    for split, stamps in [('train', TRAIN), ('val', VAL)]:
        for sub in ('images', 'labels'):
            (dataset/sub/split).mkdir(parents=True)
        for stamp in stamps:
            path = sources[stamp]
            name = path.parent.name
            image = cv2.imread(str(path))
            if image is None or not cv2.imwrite(str(dataset/'images'/split/(name+'.png')), image):
                raise OSError(f'图像读写失败 {path}')
            line = '' if stamp in NEGATIVE else label(image)
            (dataset/'labels'/split/(name+'.txt')).write_text(line)
    (dataset/'data.yaml').write_text(
        f'path: {dataset.resolve()}\ntrain: images/train\nval: images/val\nnames: [cylinder]\n')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('dataset', type=Path, help='新数据集目录，拒绝覆盖既有标注')
    prepare(parser.parse_args().dataset)
