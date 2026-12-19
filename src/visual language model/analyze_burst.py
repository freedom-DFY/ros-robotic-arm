"""离线复查一组腕部深度，保留无效帧，不插值。"""
import argparse
import csv
import json
from pathlib import Path

import numpy as np

from d435i_probe import SAMPLES, hz, sample, statistics, write_json


def analyze(folder, u, v):
    with np.load(folder / "depth60.npz") as data:
        stamps, depth = data["ns"], data["z"]
    if len(depth) != SAMPLES or len(stamps) != SAMPLES or np.any(np.diff(stamps) <= 0):
        raise ValueError("需要 60 帧时间严格递增的深度数据")
    rows = [(int(t), *sample(z, u, v)) for t, z in zip(stamps, depth)]
    result = dict(u=u, v=v, hz=hz(stamps), **statistics(rows))
    ticks = np.array(json.loads((folder / "ticks.json").read_text()))
    if ticks.size:
        result["tick_min"] = ticks[:, 1:].min(axis=0).tolist()
        result["tick_max"] = ticks[:, 1:].max(axis=0).tolist()
    base = folder / f"point_{u}_{v}"
    write_json(base.with_suffix(".json"), result)
    with base.with_suffix(".csv").open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["stamp_ns", "z_mm", "valid_pixels"])
        writer.writerows(rows)
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    parser.add_argument("u", type=int)
    parser.add_argument("v", type=int)
    args = parser.parse_args()
    print(json.dumps(analyze(args.folder, args.u, args.v), ensure_ascii=False, indent=2))
