from typing import Optional
from constant import INFO_WEIGHT, DISTANCE_WEIGHT
from helper import debug
from model import CELL_SIZE, Cell, Coordinate, Frontier

class FrontierExplorer:

    def __init__(self, grid):
        self.grid = grid
    
    def closest_free_cell(self, robot: Cell, max_radius: int = 10) -> Optional[Coordinate]:
        for i in range(1, max_radius):
            for dx in range(-i, i + 1):
                for dy in range(-i, i + 1):
                    candidate = Cell(robot.x + dx, robot.y + dy)
                    if self.grid.is_free(candidate):
                        return candidate
        return None
    
    def find_frontiers(self) -> list[Cell]:
        frontiers = []
        for cell in self.grid.known_cells():
            if not self.grid.is_free(cell):
                continue
            for neighbor in self.grid.neighbors(cell):
                if self.grid.is_unknown(neighbor):
                    frontiers.append(cell)
                    break
        return frontiers
    
    def _chebyshev_distance(self, a: Coordinate, b: Coordinate) -> int:
        return max(abs(a.x - b.x), abs(a.y - b.y))
    
    def choose_goal(self, robot: Cell) -> Optional[Frontier]:
        frontiers = self.find_frontiers()
        if not frontiers:
            debug("[frontier] No frontiers found")
            return None
        
        frontier_set = set(frontiers)
        travel_costs, _ = self.grid.multi_target_bfs(robot, frontier_set)

        debug("\n[Frontier] === GOAL SELECTION ===")
        debug(f"[Frontier] Robot at {robot}and found {len(frontiers)} frontiers")

        best: Optional[Frontier] = None

        for i, cell in enumerate(frontiers):
            if cell not in travel_costs:
                debug(f"[Frontier] Frontier {cell} is unreachable")
                continue
            
            travel_cost = travel_costs[cell]
            info = self.grid.estimate_info_gain(cell)

            score = INFO_WEIGHT * info - DISTANCE_WEIGHT * travel_cost

            candidate = Frontier(cell, score, info, travel_cost)

            is_best = best is None or score > best.score
            marker = " ← BEST" if is_best else ""
            debug(f"[Frontier] Frontier {i}: {cell} - Info: {info:.2f}, Travel Cost: {travel_cost}, Score: {score:.2f}{marker}")

            if is_best:
                best = candidate
        
        if best:
            debug(f"[Frontier] Chosen frontier at {best.cell} with score {best.score:.2f}, info gain {best.info_gain:.2f}, and travel cost {best.travel_cost}")
        else:
            debug("[Frontier] No reachable frontiers found")
        
        return best
    
    def shortest_path(
        self,
        start: Cell,
        goal: Cell,
        allow_buffer: bool = False,
    ) -> list[Cell]:
        travel_costs, came_from = self.grid.multi_target_bfs(start, {goal}, allow_buffer=allow_buffer)

        if goal not in travel_costs:
            return []
        
        path: list[Coordinate] = []
        current: Optional[Cell] = goal
        while current is not None:
            path.append(current.to_coordinate())
            current = came_from[current]
        
        path.reverse()
        return path
    
    def compress_path(
            self,
            path: list[Coordinate],
            allow_buffer: bool = False,
    ) -> list[Coordinate]:
        if len(path) <= 2:
            return path
        
        waypoints: list[Coordinate] = []
        anchor_idx = 0

        i = 1
        while i < len(path):
            if not self.grid.los(path[anchor_idx], path[i], allow_buffer=allow_buffer):
                waypoint = path[i - 1]
                if waypoint != path[anchor_idx]:
                    waypoints.append(waypoint)
                anchor_idx = i - 1
            i += 1
        if not waypoints or waypoints[-1] != path[-1]:
            waypoints.append(path[-1])
        debug(f"[Path Compression] The waypoints are: {waypoints}")
        return waypoints