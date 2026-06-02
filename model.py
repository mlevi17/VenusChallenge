from dataclasses import dataclass

OBSTACLE = 255
BUFFER = 254
FREE = 0
UNKNOWN = -1
BUFFER_AREA = 8

@dataclass (frozen=True)
class Cell:
    x: int
    y: int
