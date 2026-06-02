import helper
from model import BUFFER_AREA, CELL_SIZE, Cell, OBSTACLE, BUFFER, FREE, UNKNOWN, Coordinate, Coordinate

class Grid:

    CARDINAL = ((0, 1), (1, 0), (0, -1), (-1, 0))
    ALL_8 = ((0, 1), (1, 0), (0, -1), (-1, 0), (1, 1), (1, -1), (-1, 1), (-1, -1))

    def __init__(self):
        self.cells: dict[Cell, int] = {}
        self.modified_cells: set[Cell] = set()
        self.min_x = self.max_x = 0
        self.min_y = self.max_y = 0
    
    def get(self, cell: Cell) -> int:
        return self.cells.get(cell, -1)
    
    # Only set the values if its higher or if force
    def set(self, cell: Cell, value: int, force=False):
        previous = self.get(cell)

        if previous and previous > value and not force:
            return
        if previous is None or previous != value or force:
            self.modified_cells.add(cell)
        
        self.cells[cell] = value
        self.expand_bounds(cell)
        if value == OBSTACLE:
            self._inflate_buffer(cell, BUFFER_AREA)
    
    def _inflate_buffer(self, cell: Cell, buffer: int):
        for dx in range(-buffer, buffer + 1):
            for dy in range(-buffer, buffer + 1):
                if dx == 0 and dy == 0:
                    continue
                n = Cell(cell.x + dx, cell.y + dy)
                self.set(n, BUFFER)

    def _expand_bounds(self, cell: Cell):
        self.min_x = min(self.min_x, cell.x)
        self.max_x = max(self.max_x, cell.x)
        self.min_y = min(self.min_y, cell.y)
        self.max_y = max(self.max_y, cell.y)

    def neighbors(self, cell: Cell, cardinal_only=False) -> list[Cell]:
        directions = self.CARDINAL if cardinal_only else self.ALL_8
        return [Cell(cell.x + dx, cell.y + dy) for dx, dy in directions]
    
    def is_unknown(self, cell: Cell) -> bool:
        return self.get(cell) == UNKNOWN
    def is_free(self, cell: Cell) -> bool:
        return self.get(cell) == FREE
    def is_obstacle(self, cell: Cell) -> bool:
        return self.get(cell) == OBSTACLE
    def is_buffer(self, cell: Cell) -> bool:
        return self.get(cell) == BUFFER
    
    def is_traversable(self, cell: Cell, allow_buffer=True, allow_unknown=False) -> bool:
        if self.is_free(cell):
            return True
        if allow_buffer and self.is_buffer(cell):
            return True
        if allow_unknown and self.is_unknown(cell):
            return True
        return False
    
    def known_cells(self):
        return self.cells.keys()
    
    #Todo assumes unity sends cord of sensor but will send robot coord
    def apply_scan(self, packet:dict):
        for ray in packet.get("rays", []):
            coord = Coordinate(ray.get("x"), ray.get("y"))
            theta = ray.get("theta") # world angle
            distance = ray.get("distance")
            is_cliff = ray.get("isCliff", False)

            print(f"[scan:ray] robot=({coord.x}, {coord.y}), theta={theta}, distance={distance}, isCliff={is_cliff}")

            dir_x, dir_y = helper.angle_to_vector(theta)
            if is_cliff:
                self.set(coord.to_cell(), OBSTACLE)
            if distance < 0: #no obstacle hit
                for x, y in helper.voxel_ray_cast(coord, (dir_x, dir_y), distance, cell_size=CELL_SIZE):
                    self.set(Cell(x, y), FREE)
                continue
            else:
                for x, y in helper.voxel_ray_cast(coord, (dir_x, dir_y), distance - 1e-9, cell_size=CELL_SIZE):
                    self.set(Cell(x, y), FREE)
                hit_cell = Coordinate(coord.x + dir_x * distance, coord.y + dir_y * distance).to_cell()
                self.set(hit_cell, OBSTACLE)