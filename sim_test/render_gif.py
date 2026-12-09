#!/usr/bin/env python3
"""
Animated top view of the two evaluation runs from the logged poses:
  render_gif.py out.gif <prefix_test_controller> <prefix_test_controller_ca>
Map convention of rp_commons: x = col * 0.1, y = -(row + 1) * 0.1.
"""
import csv, io, sys
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Circle
from PIL import Image

RES = 0.1
def load(prefix):
    P = np.array([[float(r['t']), float(r['x']), float(r['y']), float(r['yaw'])] for r in csv.DictReader(open(prefix + '_poses.csv'))])
    W = np.array([[float(r['x']), float(r['y'])] for r in csv.DictReader(open(prefix + '_path.csv'))])
    return P, W
runs = [(load(sys.argv[2]), 'assets/diag_small.png', 'Path following'),
        (load(sys.argv[3]), 'assets/diag_small_obstacles.png', 'Unexpected obstacles (not in the planner map)')]
frames = []
n = 70
for f in np.linspace(0, 1, n):
    fig, axes = plt.subplots(1, 2, figsize=(10, 5.2), dpi=90); fig.patch.set_facecolor('white')
    for ax, ((P, W), img, title) in zip(axes, runs):
        m = np.array(Image.open(img).convert('L')) < 128
        H, Wd = m.shape
        ax.imshow(np.where(m, 0.15, 1.0), cmap='gray', vmin=0, vmax=1, extent=(0, Wd * RES, -H * RES, 0))
        ax.plot(W[:, 0], W[:, 1], '--', color='#257de0', lw=1.2, label='planned path')
        k = max(1, int(f * (len(P) - 1)))
        ax.plot(P[:k, 1], P[:k, 2], color='#f47230', lw=2, label='robot')
        x, y, yaw = P[k - 1, 1:]
        ax.add_patch(Circle((x, y), 0.2, color='#f47230'))
        lo = np.minimum(W.min(0), P[:, 1:3].min(0)) - 1.0; hi = np.maximum(W.max(0), P[:, 1:3].max(0)) + 1.0
        ax.set_xlim(lo[0], hi[0]); ax.set_ylim(lo[1], hi[1]); ax.set_aspect('equal'); ax.axis('off')
        ax.set_title(title, fontsize=10)
    axes[0].legend(loc='lower left', fontsize=8, frameon=False)
    fig.tight_layout(); buf = io.BytesIO(); fig.savefig(buf, format='png'); plt.close(fig)
    frames.append(Image.open(buf).convert('P', palette=Image.ADAPTIVE, colors=48))
frames[0].save(sys.argv[1], save_all=True, append_images=frames[1:] + [frames[-1]] * 15, duration=90, loop=0, optimize=True)
print(sys.argv[1], len(frames))
