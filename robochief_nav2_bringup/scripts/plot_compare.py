#!/usr/bin/env python3
"""Plot compare.sh runs: plot_compare.py out.png <dir> <scenario> <tag>... (tag = file stem, e.g. cpp_boxes_Spline)"""
import json, sys
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import FancyBboxPatch, Rectangle

out, d, scen, tags = sys.argv[1], sys.argv[2], sys.argv[3], sys.argv[4:]
fig, (ax, av) = plt.subplots(2, 1, figsize=(11, 9), gridspec_kw=dict(height_ratios=[2, 1]))
colors = ['#1f77b4', '#d62728', '#2ca02c', '#9467bd']
for k, tag in enumerate(tags):
    z = np.load(f'{d}/{tag}.npz')
    L = z['log']
    if k == 0:
        for bx, by in z['boxes']:
            ax.add_patch(Rectangle((bx - .5, by - .5), 1, 1, color='0.3'))
            ax.add_patch(FancyBboxPatch((bx - .5, by - .5), 1, 1, boxstyle='round,pad=0.445', fill=False, ls='--', ec='0.5'))
    res = json.loads(str(z['results']))
    lab = f"{tag.replace('_' + scen, '')}: {sum(r['time'] for r in res):.1f} s, " + \
          f"{sum(r['status'] == 'ok' for r in res)}/{len(res)} ok"
    if any(r['min_clear'] is not None for r in res):
        lab += f", min clearance {min(r['min_clear'] for r in res):.2f} m"
    ax.plot(L[:, 1], L[:, 2], color=colors[k], lw=1.6, label=lab)
    av.plot(L[:, 0] - L[0, 0], np.hypot(L[:, 4], L[:, 5]), color=colors[k], lw=1.2, label=tag)
ax.set_aspect('equal'); ax.grid(alpha=.3); ax.legend(loc='upper left', fontsize=9)
ax.set_title(f'{scen}: executed paths (boxes = Vicon objects, dashed = 0.445 m planner clearance)')
av.set_xlabel('t [s]'); av.set_ylabel('speed [m/s]'); av.grid(alpha=.3)
fig.tight_layout(); fig.savefig(out, dpi=110)
