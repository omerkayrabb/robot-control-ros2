#!/usr/bin/env python3
"""Draw DH frames directly from the robot kinematic model."""
from pathlib import Path
import sys
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tests'))
from verify_model import dh

out = Path(__file__).resolve().parent
q = np.array([.4, -1.0, .7, .3, .6, -.4])
transforms = [np.eye(4)]
for index, angle in enumerate(q):
    transforms.append(transforms[-1] @ dh(index, angle))
points = np.array([t[:3, 3] for t in transforms])
fig = plt.figure(figsize=(9, 5.6), facecolor='white')
ax = fig.add_subplot(111, projection='3d')
ax.plot(*points.T, color='#4b5563', linewidth=3, marker='o', markersize=4)
colors = ['#dc2626', '#16a34a', '#2563eb']
for index, transform in enumerate(transforms):
    origin = transform[:3, 3]
    for axis, color in enumerate(colors):
        direction = transform[:3, axis] * .10
        ax.quiver(*origin, *direction, color=color, arrow_length_ratio=.24, linewidth=1.3)
    offset = np.array([0, .015, .025]) if index != 5 else np.array([0, -.04, -.04])
    ax.text(*(origin + offset), f'$O_{index}$', fontsize=10, color='#111827')
ax.set_xlabel('$x_0$ [m]'); ax.set_ylabel('$y_0$ [m]'); ax.text2D(.94, .50, '$z_0$ [m]', transform=ax.transAxes, rotation=90)
ax.set_box_aspect((1.2, .7, .9)); ax.view_init(25, -60)
ax.set_title('Classical DH frames at a nonzero reference configuration\nRed: x axes    Green: y axes    Blue: z axes', fontsize=11, pad=12)
fig.tight_layout()
fig.savefig(out / 'dh_frames.pdf', bbox_inches='tight')
fig.savefig(out / 'dh_frames.png', dpi=170, bbox_inches='tight')
plt.close(fig)
