from dataclasses import dataclass

OBSTACLE = 255
BUFFER = 254
FREE = 0
UNKNOWN = -1
BUFFER_AREA = 8
CELL_SIZE = 3
SCAN_RANGE = 30
@dataclass (frozen=True)
class Cell:
    x: int
    y: int

@dataclass
class Coordinate:
    x: float
    y: float

    def to_cell(self) -> Cell:
        return Cell(int(self.x // CELL_SIZE), int(self.y // CELL_SIZE))
