import math
from constant import DEBUGMODE

def debug(message, flush=True):
    if DEBUGMODE:
        print(message, flush=flush)

def clamp(value, min_value, max_value):
    return max(min_value, min(value, max_value))

def angle_to_vector(angle_degrees):
    radians = math.radians(angle_degrees)
    return math.sin(radians), math.cos(radians)

def cliff_bit(cliff_hex: str, index: int) -> bool:
    """Decode ray `index`'s line/cliff flag from the packed hex bitmask.

    The firmware packs one bit per ray, LSB-first within each hex nibble
    (bit i lives in nibble i//4, position i%4). Out-of-range -> not a cliff.
    """
    nibble = index // 4
    if nibble >= len(cliff_hex):
        return False
    return bool((int(cliff_hex[nibble], 16) >> (index % 4)) & 1)

def voxel_ray_cast(origin, direction, max_distance, cell_size):
    cx = origin.x / cell_size
    cy = origin.y / cell_size

    map_x = int(math.floor(cx))
    map_y = int(math.floor(cy))

    delta_dist_x = abs(1 / direction[0]) if direction[0] != 0 else float('inf')
    delta_dist_y = abs(1 / direction[1]) if direction[1] != 0 else float('inf')

    if direction[0] < 0:
        step_x = -1
        side_dist_x = (cx - map_x) * delta_dist_x
    else:
        step_x = 1
        side_dist_x = (map_x + 1 - cx) * delta_dist_x
    if direction[1] < 0:
        step_y = -1
        side_dist_y = (cy - map_y) * delta_dist_y
    else:
        step_y = 1
        side_dist_y = (map_y + 1 - cy) * delta_dist_y

    max_distance_in_cells = max_distance / cell_size
    distance_traveled = 0

    while distance_traveled < max_distance_in_cells -1e-9:
        
        yield map_x, map_y

        if side_dist_x < side_dist_y:
            map_x += step_x
            distance_traveled = side_dist_x
            side_dist_x += delta_dist_x
        else:
            map_y += step_y
            distance_traveled = side_dist_y
            side_dist_y += delta_dist_y

 