#!/usr/bin/env python3
"""Offscreen PNG rendering of STARK legacy-VTK output with matplotlib (Agg).

usage: render_frames.py <output_root> <png_dir> [scene ...]
For every scene folder under <output_root> it groups files <mesh>_<frame>.vtk by frame,
picks first / middle / last frames and draws all meshes of a frame together.
"""
import os
import re
import sys
from collections import defaultdict

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection, Line3DCollection


def read_vtk(path):
    data = open(path, "rb").read()
    pos = 0

    def line():
        nonlocal pos
        end = data.index(b"\n", pos)
        s = data[pos:end].decode("ascii", "replace").strip()
        pos = end + 1
        return s

    line(); line()
    fmt = line().upper()
    binary = fmt.startswith("BINARY")
    pts = np.zeros((0, 3)); cells = []; types = []
    while pos < len(data):
        s = line()
        if not s:
            continue
        tok = s.split()
        key = tok[0].upper()
        if key == "DATASET":
            continue
        if key == "POINTS":
            n = int(tok[1]); dt = tok[2].lower()
            if binary:
                d = np.dtype(">f4" if dt == "float" else ">f8")
                pts = np.frombuffer(data, d, 3 * n, pos).reshape(n, 3).astype(float); pos += 3 * n * d.itemsize
            else:
                vals = []
                while len(vals) < 3 * n:
                    vals += line().split()
                pts = np.array(vals, float).reshape(n, 3)
        elif key == "CELLS":
            n, size = int(tok[1]), int(tok[2])
            if binary:
                arr = np.frombuffer(data, ">i4", size, pos); pos += 4 * size
            else:
                vals = []
                while len(vals) < size:
                    vals += line().split()
                arr = np.array(vals, int)
            i = 0
            for _ in range(n):
                k = arr[i]; cells.append(arr[i + 1:i + 1 + k].tolist()); i += k + 1
        elif key == "CELL_TYPES":
            n = int(tok[1])
            if binary:
                types = np.frombuffer(data, ">i4", n, pos).tolist(); pos += 4 * n
            else:
                vals = []
                while len(vals) < n:
                    vals += line().split()
                types = [int(v) for v in vals]
            break
        else:
            break
    return pts, cells, types


def faces_of(cells):
    tris, segs = [], []
    face_count = defaultdict(int); face_ref = {}
    for c in cells:
        if len(c) == 2:
            segs.append(c)
        elif len(c) == 3:
            tris.append(c)
        elif len(c) == 4:  # tet -> boundary faces
            for f in ((c[0], c[1], c[2]), (c[0], c[1], c[3]), (c[0], c[2], c[3]), (c[1], c[2], c[3])):
                key = tuple(sorted(f)); face_count[key] += 1; face_ref[key] = f
    tris += [list(face_ref[k]) for k, v in face_count.items() if v == 1]
    return tris, segs


def render(files, out_png, title):
    fig = plt.figure(figsize=(6, 6))
    ax = fig.add_subplot(111, projection="3d")
    allp = []
    colors = plt.cm.tab10.colors
    for i, f in enumerate(sorted(files)):
        try:
            pts, cells, _ = read_vtk(f)
        except Exception as e:  # noqa
            print(f"  skip {f}: {e}"); continue
        if len(pts) == 0:
            continue
        tris, segs = faces_of(cells)
        if tris:
            pc = Poly3DCollection(pts[np.array(tris)], facecolor=colors[i % 10], edgecolor="k", linewidths=0.1, alpha=0.6)
            ax.add_collection3d(pc)
        if segs:
            ax.add_collection3d(Line3DCollection(pts[np.array(segs)], colors=[colors[i % 10]], linewidths=0.6))
        allp.append(pts)
    if not allp:
        plt.close(fig); return False
    P = np.vstack(allp); c = 0.5 * (P.min(0) + P.max(0)); r = 0.5 * (P.max(0) - P.min(0)).max() + 1e-6
    ax.set_xlim(c[0] - r, c[0] + r); ax.set_ylim(c[1] - r, c[1] + r); ax.set_zlim(c[2] - r, c[2] + r)
    ax.set_title(title, fontsize=9); ax.view_init(elev=20, azim=60)
    fig.savefig(out_png, dpi=90); plt.close(fig)
    return True


def main():
    root, outdir = sys.argv[1], sys.argv[2]
    only = set(sys.argv[3:])
    os.makedirs(outdir, exist_ok=True)
    n = 0
    for scene in sorted(os.listdir(root)):
        sdir = os.path.join(root, scene)
        if not os.path.isdir(sdir) or scene.startswith("codegen") or scene == "png" or (only and scene not in only):
            continue
        frames = defaultdict(list)
        for dirpath, _, fnames in os.walk(sdir):
            for fn in fnames:
                m = re.match(r"(.*)_(\d+)\.vtk$", fn)
                if m:
                    frames[int(m.group(2))].append(os.path.join(dirpath, fn))
        if not frames:
            continue
        keys = sorted(frames)
        for k in sorted({keys[0], keys[len(keys) // 2], keys[-1]}):
            png = os.path.join(outdir, f"{scene}_frame{k:04d}.png")
            if render(frames[k], png, f"{scene} frame {k}"):
                n += 1; print(f"[render] {png}")
    print(f"[render] wrote {n} PNG files to {outdir}")


if __name__ == "__main__":
    main()
