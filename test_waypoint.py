"""Throwaway manual-drive harness.

Same loop as main.main(), but instead of FrontierExplorer.choose_goal picking a
goal, you type a goal cell on the command line for each scan. Lets you steer the
robot to a known spot to sanity-check pathing / movement.

Run with:  python test_waypoint.py
(Delete this file when done; it is not part of the real pipeline.)
"""
import time

from constant import DEBUG_INTERVAL, SIMULATING, VISUALIZER_HOST, VISUALIZER_PORT
from frontier import FrontierExplorer
import grid as Grid
from model import CELL_SIZE, Cell, Coordinate
import udp
from clustersort import GlobalPointAccumulator
from helper import debug
from mqtt import MQTTBridge


def prompt_for_goal(robot):
    """Ask the operator for a goal cell instead of choosing a frontier.

    Returns the goal Cell, or None to send an empty path (skip this scan).
    """
    debug(f"[manual] robot at cell {robot} (world {robot.to_coordinate()})")
    raw = input("Enter goal CELL as 'x y' (blank to skip): ").strip()
    if not raw:
        return None
    try:
        x_str, y_str = raw.split()
        return Cell(int(x_str), int(y_str))
    except ValueError:
        debug(f"[manual] could not parse '{raw}', skipping")
        return None


def main():
    grid = Grid.Grid()
    explorer = FrontierExplorer(grid)
    visualizer = udp.UDPClient(local_host="127.0.0.1", local_port=5007, remote_host=VISUALIZER_HOST, remote_port=VISUALIZER_PORT)
    cluster = GlobalPointAccumulator(min_points_for_certainty=6, visualizer=visualizer)
    simulator = None
    if SIMULATING:
        debug("Running in SIMULATION MODE. Set SIMULATING=False to connect to the real MQTT bridge.")
        simulator = udp.UDPClient(local_host="0.0.0.0", local_port=5005)
    else:
        debug("Running in REAL MODE. Set SIMULATING=True to connect to the simulator instead.")
        simulator = MQTTBridge()
    debug("Listening for messages... (MANUAL WAYPOINT MODE)")

    last_periodic = 0.0
    last_cluster = 0.0
    try:
        while True:
            msg = simulator.recv_json()   # returns None on the 0.1s timeout
            if msg is not None:
                packet, addr = msg
                if packet:
                    handle_packet(grid, explorer, simulator, packet, addr)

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


def handle_packet(grid, explorer, simulator, packet, addr):
    """Same as main.handle_packet, but the goal comes from the operator."""
    packet_type = packet.get("type", "unknown")
    sequence = int(packet.get("sequence", 0))

    if packet_type == "hello":
        debug(f"[hello] from {simulator.remote_host}:{simulator.remote_port} seq={sequence}")
        simulator.send_json({"type": "command", "action": "configure",
                             "reconfigure": False, "sequence": sequence}, addr=addr)
        return

    if packet_type == "ok":
        debug(f"[ok] seq={sequence}, sending start")
        simulator.send_json({"type": "command", "action": "start", "sequence": sequence}, addr=addr)
        return

    if packet_type in ("ack", "sample"):
        debug(f"[{packet_type}] seq={sequence}")
        return

    if packet_type != "scan":
        debug(f"[ignored] type={packet_type} from {simulator.remote_host}:{simulator.remote_port}")
        return

    if not packet.get("rd"):
        debug(f"[scan] empty ray list seq={sequence}, skipping")
        return

    grid.apply_scan(packet)

    pose = packet.get("pose") or {}
    grid.robot_pose = {
        "x": pose.get("x", 0.0),
        "y": pose.get("y", 0.0),
        "theta": pose.get("theta", 0.0),
    }
    robot = Coordinate(pose.get("x", 0.0), pose.get("y", 0.0)).to_cell()
    grid.set_spawn_area(robot, radius=2)

    goal = prompt_for_goal(robot)

    if goal is not None:
        full_path = explorer.shortest_path(robot, goal)
        waypoints = explorer.compress_path(full_path)
        if waypoints:
            # Reachable through known free space: send the compressed BFS path.
            payload = [{"x": wp.x, "y": wp.y} for wp in waypoints]
            kind = "path"
        else:
            # No path through known cells (target is unknown/unscanned, like a far
            # cell). For a manual test just drive straight to the point so the robot
            # still moves and reveals new territory on the way.
            world = goal.to_coordinate()
            payload = [{"x": world.x, "y": world.y}]
            kind = "direct"
        simulator.send_json({
            "type": "command",
            "action": "move",
            "path": payload,
            "message": "manual_waypoint",
            "sequence": sequence,
        }, addr=addr)
        debug(f"[scan] seq={sequence} goal={goal} ({kind}) waypoints={len(payload)} known={len(grid.cells)}")
    else:
        simulator.send_json({
            "type": "command",
            "action": "move",
            "path": [],
            "message": "manual_skip",
            "sequence": sequence,
        }, addr=addr)
        debug(f"[scan] seq={sequence} skipped (no waypoint), known={len(grid.cells)}")


def publish_debug(grid, visualizer):
    debug_cells = grid.debug_cells(500)
    pose = grid.robot_pose

    if not debug_cells and pose is None:
        return

    cmd = {
        "type": "command",
        "action": "move",
        "path": [],
        "message": "periodic_debug",
        "debugCells": debug_cells,
        "cellSize": CELL_SIZE,
    }
    if pose is not None:
        cmd["robotPose"] = pose

    try:
        visualizer.send_json(cmd)
        for c in debug_cells:
            grid.modified_cells.discard(Cell(c["x"], c["y"]))
        debug(f"[periodic] sent {len(debug_cells)} debug cells + pose={pose is not None} to {VISUALIZER_HOST}:{VISUALIZER_PORT}")
    except Exception as e:
        debug(f"[periodic] send failed: {e}")


if __name__ == "__main__":
    main()
