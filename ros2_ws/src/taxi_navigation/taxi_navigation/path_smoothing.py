import math


def smooth_path(waypoints, corner_cut=0.8, spacing=0.1):
    """Round corners using quadratic Bézier curves."""

    points = [tuple(map(float, p)) for p in waypoints]

    if len(points) < 2:
        return points

    result = [points[0]]

    def add_line(target):
        start = result[-1]
        length = math.dist(start, target)
        steps = max(1, math.ceil(length / spacing))

        for j in range(1, steps + 1):
            t = j / steps
            result.append((
                start[0] + t * (target[0] - start[0]),
                start[1] + t * (target[1] - start[1]),
            ))

    for i in range(1, len(points) - 1):
        a, b, c = points[i - 1:i + 2]

        len_in = math.dist(a, b)
        len_out = math.dist(b, c)

        if min(len_in, len_out) < 1e-6:
            continue

        d = min(corner_cut, 0.4 * len_in, 0.4 * len_out)

        entry = (
            b[0] - d * (b[0] - a[0]) / len_in,
            b[1] - d * (b[1] - a[1]) / len_in,
        )

        exit = (
            b[0] + d * (c[0] - b[0]) / len_out,
            b[1] + d * (c[1] - b[1]) / len_out,
        )

        add_line(entry)

        steps = max(2, math.ceil(2 * d / spacing))

        for j in range(1, steps + 1):
            t = j / steps

            result.append((
                (1-t)**2 * entry[0] + 2*(1-t)*t*b[0] + t**2 * exit[0],
                (1-t)**2 * entry[1] + 2*(1-t)*t*b[1] + t**2 * exit[1],
            ))

    add_line(points[-1])

    return result