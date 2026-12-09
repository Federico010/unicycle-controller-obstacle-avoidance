#!/usr/bin/env python3
"""Mean and max distance of the logged robot poses from the planned path: path_deviation.py <out_prefix>"""
import csv, sys, numpy as np
P = np.array([[float(r['x']), float(r['y'])] for r in csv.DictReader(open(sys.argv[1] + '_poses.csv'))])
W = np.array([[float(r['x']), float(r['y'])] for r in csv.DictReader(open(sys.argv[1] + '_path.csv'))])
def d(p):
    a, b = W[:-1], W[1:]; ab = b - a; t = np.clip(((p - a) * ab).sum(1) / np.maximum((ab * ab).sum(1), 1e-9), 0, 1)
    return np.min(np.linalg.norm(a + t[:, None] * ab - p, axis=1))
D = np.array([d(p) for p in P]); print(f'{sys.argv[1].split("/")[-1]}: mean deviation {D.mean():.3f} m, max {D.max():.3f} m')
