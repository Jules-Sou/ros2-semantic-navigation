"""Estimation geometrique des distances de securite."""

import math


ROBOT_RADIUS = 0.35
HUMAN_RADIUS = 0.25

TABLE_LEG_HALF_SIZE = 0.035

TABLE_LEGS = (
    (-0.52, -0.27),
    (-0.52,  0.27),
    ( 0.52, -0.27),
    ( 0.52,  0.27)
)


def human_clearance(rx, ry, hx, hy):

    if not all(map(math.isfinite, (rx, ry, hx, hy))):
        return math.nan

    distance = math.hypot(rx - hx, ry - hy)

    return max(
        0.0,
        distance - ROBOT_RADIUS - HUMAN_RADIUS
    )


def table_clearance(rx, ry, tx, ty, table_yaw=0.0):

    if not all(map(
        math.isfinite,
        (rx, ry, tx, ty, table_yaw)
    )):
        return math.nan

    # Transformation vers le repere local de la table.
    dx = rx - tx
    dy = ry - ty

    c = math.cos(table_yaw)
    s = math.sin(table_yaw)

    local_x = c * dx + s * dy
    local_y = -s * dx + c * dy

    distances = []

    for lx, ly in TABLE_LEGS:

        qx = max(
            abs(local_x - lx) - TABLE_LEG_HALF_SIZE,
            0.0
        )

        qy = max(
            abs(local_y - ly) - TABLE_LEG_HALF_SIZE,
            0.0
        )

        distance = math.hypot(qx, qy)

        distances.append(
            max(0.0, distance - ROBOT_RADIUS)
        )

    return min(distances)


def minimum_clearance(human, table):

    if not all(map(math.isfinite, (human, table))):
        return math.nan

    return min(human, table)
