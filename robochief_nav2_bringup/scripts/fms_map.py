#!/usr/bin/env python3
"""robochief-fms map (maps/*.yaml: '#'/'.' grid, top row = +y, origin = lower-left corner) ->
nav2 map_server map (PGM + yaml), upsampled to `res` (default 0.05 m, the costmaps' resolution).

    fms_map.py <fms map.yaml> <out stem> [--res 0.05]     # writes <stem>.pgm and <stem>.yaml
"""
import argparse
import pathlib

import numpy as np
import yaml


def convert(fms, res=0.05):
    rows = [r for r in fms['grid'].splitlines() if r]
    occ = np.array([[c == '#' for c in r] for r in rows])           # row 0 = top = +y, as PGM
    k = int(round(float(fms['resolution']) / res))
    assert abs(k * res - float(fms['resolution'])) < 1e-9, 'map resolution must be a multiple of res'
    img = np.where(np.kron(occ, np.ones((k, k), bool)), 0, 254).astype(np.uint8)   # 0 = occupied
    return img, dict(resolution=res, origin=[float(fms['origin'][0]), float(fms['origin'][1]), 0.0],
                     negate=0, occupied_thresh=0.65, free_thresh=0.196, mode='trinary')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('fms_map')
    ap.add_argument('out')
    ap.add_argument('--res', type=float, default=0.05)
    a = ap.parse_args()
    img, meta = convert(yaml.safe_load(pathlib.Path(a.fms_map).read_text()), a.res)
    out = pathlib.Path(a.out)
    with open(out.with_suffix('.pgm'), 'wb') as f:
        f.write(b'P5\n%d %d\n255\n' % (img.shape[1], img.shape[0]) + img.tobytes())
    meta['image'] = out.with_suffix('.pgm').name
    out.with_suffix('.yaml').write_text(yaml.safe_dump(meta, sort_keys=False))
    print(f'{out}.pgm: {img.shape[1]}x{img.shape[0]} px at {a.res} m, origin {meta["origin"][:2]}')


if __name__ == '__main__':
    main()
