from __future__ import annotations
from dataclasses import dataclass

OBSTACLE = 255
BUFFER = 254
FREE = 0
UNKNOWN = -1
BUFFER_AREA = 4
CELL_SIZE = 3
SCAN_RANGE = 100
ARM_SIZE = 8

CELL_TYPE_NAMES = {
    OBSTACLE: "obstacle",
    BUFFER: "buffer",
    FREE: "free",
    UNKNOWN: "unknown",
}



@dataclass (frozen=True)
class Cell:
    x: int
    y: int

    def to_coordinate(self) -> Coordinate:
        return Coordinate(self.x * CELL_SIZE + CELL_SIZE / 2, self.y * CELL_SIZE + CELL_SIZE / 2)

@dataclass
class Coordinate:
    x: float
    y: float

    def to_cell(self) -> Cell:
        return Cell(int(self.x // CELL_SIZE), int(self.y // CELL_SIZE))

@dataclass
class Frontier:
    cell: Cell
    score: float
    info_gain: float
    travel_cost: float