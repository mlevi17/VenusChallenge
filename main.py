import time

from constant import DEBUG_INTERVAL, SIMULATING, VISUALIZER_HOST, VISUALIZER_PORT
from frontier import FrontierExplorer
import grid as Grid
from model import BUFFER_AREA, CELL_SIZE, Cell, Coordinate
import udp
from clustersort import GlobalPointAccumulator
from helper import debug
from mqtt import MQTTBridge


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
    debug(f"Listening for messages...")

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
    """Process one incoming packet and send the matching response back to its sender.

    `addr` is the sender token from recv_json ((host, port) for UDP, "A"/"B" for the
    MQTT bridge); passing it to send_json keeps every reply bound to the robot whose
    message we just processed instead of whichever one sent last.
    """
    packet_type = packet.get("type", "unknown")
    sequence = int(packet.get("sequence", 0))
        
    if packet_type == "hello":
        # The firmware announces itself plus its stored config and waits in
        # ST_CONFIG. Accept the config as-is (reconfigure=false) so it replies
        # `ok`; color calibration is unused for exploration. See protocol_parse /
        # handle_config_cmd in the robot firmware.
        debug(f"[hello] from {simulator.remote_host}:{simulator.remote_port} seq={sequence}")
        simulator.send_json({"type": "command", "action": "configure",
                             "reconfigure": False, "sequence": sequence}, addr=addr)
        return

    if packet_type == "ok":
        # configure/commit acknowledged -> leave the handshake and start the run.
        # `start` flips the firmware into continuous scanning (ST_AWAIT_START -> ST_SCAN).
        debug(f"[ok] seq={sequence}, sending start")
        simulator.send_json({"type": "command", "action": "start", "sequence": sequence}, addr=addr)
        return

    if packet_type in ("ack", "sample"):
        # Replies to set_distance / calibrate, which we don't issue during
        # exploration. Nothing to act on.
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
        }, addr=addr)
        debug(f"[scan] seq={sequence} goal={goal.cell} waypoints={len(payload)} known={len(grid.cells)}")
    else:
        # No reachable frontier. Escape the buffer zone expanded around the robot
        # Should only happen with initial spawn and pits
        escape = explorer.closest_free_cell(robot) if grid.is_buffer(robot) else None
        if escape is not None:
            esc = escape.to_coordinate()
            simulator.send_json({
                "type": "command",
                "action": "move",
                "path": [{"x": esc.x, "y": esc.y}],
                "message": "escape_buffer",
                "sequence": sequence,
            }, addr=addr)
            debug(f"[scan] seq={sequence} stuck in buffer, escaping to {escape}")
        else:
            simulator.send_json({
                "type": "command",
                "action": "move",
                "path": [],
                "message": "no_frontier",
                "sequence": sequence,
            }, addr=addr)
            debug(f"[scan] seq={sequence} no reachable frontier, known={len(grid.cells)}")

def publish_debug(grid, visualizer):
    """Push changed cells + the latest robot pose to the Unity GridVisualizer.

    `robotPose` carries the robot's world position and Unity-frame heading so the
    visualizer can draw it. It's sent every tick a pose is known, even when no
    cells changed, so the robot marker keeps moving while the map is static.
    """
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
