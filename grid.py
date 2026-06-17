from __future__ import annotations
from collections import deque
import math
from typing import Iterable, Optional

from helper import debug, angle_to_vector, voxel_ray_cast, cliff_bit
from model import ARM_SIZE, BUFFER_AREA, CELL_SIZE, CELL_TYPE_NAMES, SCAN_RANGE, Cell, OBSTACLE, BUFFER, FREE, UNKNOWN, Coordinate

class Grid:

    CARDINAL = ((0, 1), (1, 0), (0, -1), (-1, 0))
    ALL_8 = ((0, 1), (1, 0), (0, -1), (-1, 0), (1, 1), (1, -1), (-1, 1), (-1, -1))

    def __init__(self):
        self.cells: dict[Cell, int] = {}
        self.modified_cells: set[Cell] = set()
        self.min_x = self.max_x = 0
        self.min_y = self.max_y = 0
        self.obstacles: list[tuple[float, float]] = []
        # Latest robot pose from the most recent scan, in world units / Unity-frame
        # degrees: {"x", "y", "theta"}. Forwarded to the visualizer so it can draw
        # the robot's position and orientation. None until the first scan arrives.
        self.robot_pose: Optional[dict] = None

    def get(self, cell: Cell) -> int:
        return self.cells.get(cell, -1)
    
    # Never downgrade a cell to a lower-priority value unless forced.
    def set(self, cell: Cell, value: int, force: bool = False):
        previous = self.cells.get(cell)  # None when the cell was never seen

        if not force and previous is not None and value < previous:
            return
        if previous != value:  # a brand-new cell (None) counts as a change
            self.modified_cells.add(cell)

        self.cells[cell] = value
        self._expand_bounds(cell)
        if value == OBSTACLE:
            self._inflate_buffer(cell, BUFFER_AREA)

    def _inflate_buffer(self, cell: Cell, buffer: int):
        for dx in range(-buffer, buffer + 1):
            for dy in range(-buffer, buffer + 1):
                if dx == 0 and dy == 0:
                    continue
                if abs(dx) + abs(dy) > buffer:  # diamond, not a full square
                    continue
                self.set(Cell(cell.x + dx, cell.y + dy), BUFFER)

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
    
    def set_spawn_area(self, center: Cell, radius: int):
        # `center` is the robot's cell. The robot is physically sitting in these
        # cells, so carve a guaranteed-free bubble around it -- forcing past any
        # BUFFER inflation a nearby wall pushed onto them. Without this the BFS
        # can't leave the start cell and the robot reports "stuck" with only its
        # own cell reachable. Never erase a real OBSTACLE reading, though.
        for dx in range(-radius, radius + 1):
            for dy in range(-radius, radius + 1):
                cell = Cell(center.x + dx, center.y + dy)
                if self.get(cell) == OBSTACLE:
                    continue
                self.set(cell, FREE, force=True)

    def apply_scan(self, packet:dict):
        # Compact scan format: parallel integer arrays (structure-of-arrays) plus
        # a packed hex cliff bitmask. Pose is per-ray because the robot moves
        # during the sweep. Units: rx/ry/rd in cm, ra in degrees, rd < 0 = no hit.
        rx = packet.get("rx", [])
        ry = packet.get("ry", [])
        ra = packet.get("ra", [])
        rd = packet.get("rd", [])
        cliff_hex = packet.get("rc", "")
        n = min(len(rx), len(ry), len(ra), len(rd))

        for i in range(n):
            robot = Coordinate(rx[i], ry[i]) #robot center
            theta = ra[i] # world angle
            distance = rd[i]
            is_cliff = cliff_bit(cliff_hex, i)

            dir_x, dir_y = angle_to_vector(theta)
            # The sensor sits at the end of the arm, offset from the robot
            # center along the scan direction. Rays originate there.
            origin = Coordinate(robot.x + dir_x * ARM_SIZE, robot.y + dir_y * ARM_SIZE)

            debug(f"[scan:ray] robot=({robot.x}, {robot.y}), sensor=({origin.x}, {origin.y}), theta={theta}, distance={distance}, isCliff={is_cliff}")

            if is_cliff:
                self.set(origin.to_cell(), OBSTACLE)
            if distance < 0: #no obstacle hit
                for x, y in voxel_ray_cast(origin, (dir_x, dir_y), SCAN_RANGE-ARM_SIZE , cell_size=CELL_SIZE):
                    self.set(Cell(x, y), FREE)
                continue
            else:
                for x, y in voxel_ray_cast(origin, (dir_x, dir_y), distance - 1e-9, cell_size=CELL_SIZE):
                    self.set(Cell(x, y), FREE)
                hit_cell = Coordinate(origin.x + dir_x * distance, origin.y + dir_y * distance)
                self.obstacles.append((hit_cell.x, hit_cell.y))
                self.set(hit_cell.to_cell(), OBSTACLE)

    def bounded_area(
            self,
            start: Cell,
            extras: Iterable[Cell],
            margin: int
    ):
        xs = [start.x, self.min_x, self.max_x] + [c.x for c in extras]
        ys = [start.y, self.min_y, self.max_y] + [c.y for c in extras]
        return min(xs) - margin, max(xs) + margin, min(ys) - margin, max(ys) + margin


    def multi_target_bfs(
            self,
            start: Cell,
            targets: set[Cell],
            allow_unknown=False,
            allow_buffer=False,
            search_margin: int = 4
    ):

        min_x, max_x, min_y, max_y = self.bounded_area(start, targets, margin=search_margin)

        queue = deque([start])
        came_from: dict[Cell, Optional[Cell]] = {start: None}
        cost: dict[Cell, int] = {start: 0}
        travel_costs: dict[Cell, int] = {}
        remmaining = set(targets)

        while queue and remmaining:
            current = queue.popleft()

            if current in remmaining:
                travel_costs[current] = cost[current]
                remmaining.remove(current)
            
            for neighbor in self.neighbors(current):
                if neighbor in came_from:
                    continue
                if not (min_x <= neighbor.x <= max_x and min_y <= neighbor.y <= max_y):
                    continue
                if (
                    neighbor not in targets
                    and not self.is_traversable(neighbor, allow_buffer=allow_buffer, allow_unknown=allow_unknown)
                ):
                    continue
                
                came_from[neighbor] = current
                cost[neighbor] = cost[current] + 1
                queue.append(neighbor)
        return travel_costs, came_from

    def estimate_info_gain(self, cell: Cell, radius: int = 10) -> float:
        gain = 0
        for dy in range(-radius, radius + 1):
            for dx in range(-radius, radius + 1):
                if abs(dx) + abs(dy) > radius:
                    continue
                c = Cell(cell.x + dx, cell.y + dy)
                if not self.is_unknown(c):
                    continue
                if any(self.is_free(n) for n in self.neighbors(c, cardinal_only=True)):
                    gain += 1
        return gain
    
    def los(
        self,
        a: Coordinate,
        b: Coordinate,
        allow_buffer=False,
    ) -> bool:


        dx = b.x - a.x
        dy = b.y - a.y
        distance = math.hypot(dx, dy)

        if distance < 1e-9:
            return True
        
        dir_x = dx / distance
        dir_y = dy / distance

        for x, y in voxel_ray_cast(a, (dir_x, dir_y), distance, cell_size=CELL_SIZE):
            if not self.is_traversable(Cell(x, y), allow_buffer=allow_buffer):
                return False
        return True
    
    def debug_cells(self, limit: int) -> list[dict]:
        coords = list(self.modified_cells)
        if len(coords) > limit:
            coords = coords[:limit]
        return [
            {
                "x": c.x,
                "y": c.y,
                "cellType": CELL_TYPE_NAMES.get(self.get(c), "unknown"),
                "confidence": 1.0,
                "cost": 0,
            }
            for c in coords
        ]