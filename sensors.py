"""Sensor geometry for logged frames. Inputs must be synchronized and calibrated."""
import math


def oak_cell(x_mm, y_mm, z_mm, camera_xy, heading_deg, pitch_deg=10):
    """OAK spatial point in right/down/forward axes. Heading clockwise from grid north.
    camera_xy is in metres from the southwest corner of cell (0, 0).
    """
    if z_mm <= 0 or not all(map(math.isfinite, (x_mm, y_mm, z_mm, *camera_xy,
                                               heading_deg, pitch_deg))):
        raise ValueError("invalid spatial detection")
    yaw, pitch = map(math.radians, (heading_deg, pitch_deg))
    forward = (z_mm * math.cos(pitch) - y_mm * math.sin(pitch)) / 1000
    right = x_mm / 1000
    east = camera_xy[0] + forward * math.sin(yaw) + right * math.cos(yaw)
    north = camera_xy[1] + forward * math.cos(yaw) - right * math.sin(yaw)
    if not (0 <= east < 15 and 0 <= north < 15):
        raise ValueError("detection outside grid")
    return math.floor(east), math.floor(north)


def lidar_edges(ranges, radius, margin):
    """360 one-degree bins, metres clockwise from grid north at cell centre.
    Require a clear strip through the neighbouring centre plus clearance.
    Ambiguous or missing data raises instead of declaring a passage open.
    """
    if len(ranges) != 360 or not (0 < radius and 0 < margin and radius + margin < .5):
        raise ValueError("invalid scan or clearance")
    clearance = radius + margin
    edges = {}
    for i, heading in enumerate("NESW"):
        blocked = False
        for angle in range(-89, 90):
            distance = ranges[(90*i + angle) % 360]
            if not math.isfinite(distance) or distance <= clearance:
                raise ValueError("missing range or clearance violation")
            along = distance * math.cos(math.radians(angle))
            across = abs(distance * math.sin(math.radians(angle)))
            if across <= clearance and along <= 1 + clearance:
                blocked = True
        edges[heading] = "wall" if blocked else "open"
    return edges


def benewake_metres(frame):
    """Decode a standard nine-byte centimetre-mode TF series UART frame."""
    if len(frame) != 9 or frame[:2] != b"YY" or sum(frame[:8]) % 256 != frame[8]:
        raise ValueError("invalid range frame")
    cm = int.from_bytes(frame[2:4], "little")
    strength = int.from_bytes(frame[4:6], "little")
    if not 20 <= cm <= 800 or not 100 <= strength < 65535:
        raise ValueError("unusable range")
    return cm / 100
