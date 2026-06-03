import time

from constant import DEBUG_INTERVAL, VISUALIZER_HOST, VISUALIZER_PORT
from frontier import FrontierExplorer
import grid as Grid
from model import BUFFER_AREA, CELL_SIZE, Cell, Coordinate
import udp
from clustersort import GlobalPointAccumulator
from helper import debug


def main():
    grid = Grid.Grid()
    explorer = FrontierExplorer(grid)
    cluster = GlobalPointAccumulator(min_points_for_certainty=6)
    simulator = udp.UDPClient(local_host="127.0.0.1", local_port=5005)
    visualizer = udp.UDPClient(local_host="127.0.0.1", local_port=5007, remote_host=VISUALIZER_HOST, remote_port=VISUALIZER_PORT)
    debug(f"Listening for simulator updates on {simulator.local_host}:{simulator.local_port}...")

    last_periodic = 0.0
    last_cluster = 0.0
    try:
        while True:
            msg = simulator.recv_json()   # returns None on the 0.1s timeout
            if msg is not None:
                packet, _addr = msg
                if packet:
                    handle_packet(grid, explorer, simulator, packet)

            now = time.time()
            if now - last_periodic >= DEBUG_INTERVAL:
                publish_debug(grid, visualizer)
                last_periodic = now
            if now - last_cluster >= 6.0:
                cluster.add_ready_coordinates(grid.obstacles)
                grid.obstacles.clear()
                cluster.process_and_evaluate_blocks()
                last_cluster = now

    except KeyboardInterrupt:
        debug("Server stopped.")
    finally:
        simulator.close()
        visualizer.close()


def handle_packet(grid, explorer, simulator, packet):
    """Process one incoming packet and send the matching response."""
    packet_type = packet.get("type", "unknown")
    sequence = int(packet.get("sequence", 0))

    if packet_type == "hello":
        debug(f"[hello] from {simulator.remote_host}:{simulator.remote_port} seq={sequence}")
        simulator.send_json({"type": "command", "action": "ack", "sequence": sequence})
        return

    if packet_type != "scan":
        debug(f"[ignored] type={packet_type} from {simulator.remote_host}:{simulator.remote_port}")
        return

    rays = packet.get("rays", [])
    if not rays:
        debug(f"[scan] empty ray list seq={sequence}, skipping")
        return

    grid.apply_scan(packet)

    pose = packet.get("pose") or {}
    robot = Coordinate(pose.get("x", 0.0), pose.get("y", 0.0)).to_cell()
    grid.set_spawn_area(robot, radius=2)

    goal = explorer.choose_goal(robot)

    if goal is not None:
        full_path = explorer.shortest_path(robot, goal.cell)
        waypoints = explorer.compress_path(full_path)
        payload = [{"x": wp.x, "y": wp.y} for wp in waypoints]
        simulator.send_json({
            "type": "command",
            "action": "move",
            "path": payload,
            "message": "explore_frontier",
            "sequence": sequence,
        })
        debug(f"[scan] seq={sequence} goal={goal.cell} waypoints={len(payload)} known={len(grid.cells)}")
    else:
        # No reachable frontier. The usual cause is that a late hazard inflated a
        # buffer around the robot, stranding it inside the safety margin. If we're
        # in a buffer, crawl out to the nearest free cell (matches wellp); normal
        # planning resumes on the next scan. An empty path still keeps the Unity
        # request loop alive.
        escape = explorer.closest_free_cell(robot) if grid.is_buffer(robot) else None
        if escape is not None:
            esc = escape.to_coordinate()
            simulator.send_json({
                "type": "command",
                "action": "move",
                "path": [{"x": esc.x, "y": esc.y}],
                "message": "escape_buffer",
                "sequence": sequence,
            })
            debug(f"[scan] seq={sequence} stuck in buffer, escaping to {escape}")
        else:
            simulator.send_json({
                "type": "command",
                "action": "move",
                "path": [],
                "message": "no_frontier",
                "sequence": sequence,
            })
            debug(f"[scan] seq={sequence} no reachable frontier, known={len(grid.cells)}")

def publish_debug(grid, visualizer):
    """Push changed cells to the Unity GridVisualizer (fire-and-forget)."""
    cmd = {
        "type": "command",
        "action": "move",
        "path": [],
        "message": "periodic_debug",
        "debugCells": grid.debug_cells(500),
        "cellSize": CELL_SIZE,
    }
    if not cmd["debugCells"]:
        return

    try:
        visualizer.send_json(cmd)
        for c in cmd["debugCells"]:
            grid.modified_cells.discard(Cell(c["x"], c["y"]))
        debug(f"[periodic] sent {len(cmd['debugCells'])} debug cells to {VISUALIZER_HOST}:{VISUALIZER_PORT}")
    except Exception as e:
        debug(f"[periodic] send failed: {e}")



if __name__ == "__main__":
    main()
