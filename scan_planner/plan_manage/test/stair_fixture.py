"""Generate the original switchback test geometry in memory for the GPU regression."""
import numpy as np


def stair_cloud():
    planes = []

    def plane(xs, ys, zs):
        z, y, x = np.meshgrid(zs, ys, xs, indexing="ij")
        planes.append(np.column_stack([x.ravel(), y.ravel(), z.ravel()]))

    grid = np.linspace
    width = grid(-.7, 2.3, 41)
    for floor, offset, sign in [(0., 0., 1), (3., 1.6, -1)]:
        plane(grid(-2, 1, 41), width, floor)
        y = grid(-.7 + offset, .7 + offset, 20)
        for i, count in enumerate([3, 6, 6, 5, 5, 6, 6, 5, 5, 6, 3]):
            x = grid(max(1., .85 + .3*i), min(4., 1.15 + .3*i), count)
            level = floor + sign*.15*i
            plane(x, y, level)
            if i:
                plane(x[0], y, grid(level, floor + sign*.15*(i-1), 3))
    plane(grid(4, 5.6, 23), width, 1.5)
    z = grid(0, 4.5, 61)
    for y in (-.7, 2.3):
        plane(grid(-2, 5.6, 103), y, z)
    plane(5.6, width, z)
    for y in (.7, .9):
        plane(grid(1, 4, 41), y, z)
    for x in (4., 1.):
        plane(x, grid(.7, .9, 15), z)
    return np.vstack(planes).astype("<f4")
