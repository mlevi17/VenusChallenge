import math
from dataclasses import dataclass
from enum import Enum

from helper import debug
# -- According to gemini these next 2 '#' should be included but it doesn't work for just this seperate code --

# from sklearn.cluster import DBSCAN
# import numpy as np

class CellType(str, Enum):
    UNKNOWN        = "unknown"
    FREE           = "free"
    OBSTACLE       = "obstacle"
    SAMPLE_3X3     = "sample_3x3"       
    SAMPLE_6X6     = "sample_6x6"       
    OBSTACLE_LARGE = "mountain"  
    FAULT          = "fault"            

class UpdateStatus(str, Enum):
    NEW = "NEW_CONFIRMED"
    UPGRADE = "UPGRADED"

@dataclass
class VerifiedBlock:
    coords: tuple[float, float]
    points: list[tuple[float, float]]
    width: float            
    length: float           
    estimated_size: float   
    object_type: CellType   
    total_points: int       
    status: UpdateStatus  # Added to track if it's new or an upgrade

class GlobalPointAccumulator:
    def __init__(self, min_points_for_certainty: int = 10, visualizer=None):
        self.all_historical_points = []
        self.spatial_filter = set()
        self.min_points_for_certainty = min_points_for_certainty
        self.reported_history = []
        # Optional udp.UDPClient used to forward confirmed/upgraded blocks to the
        # Unity visualizer. When None (e.g. the standalone __main__ test below)
        # detections are only printed, never sent.
        self.visualizer = visualizer

    def add_ready_coordinates(self, incoming_hit_points: list[tuple[float, float]]):
        for pt in incoming_hit_points:
            bucket = (round(pt[0] * 7) / 7, round(pt[1] * 7) / 7)
            if bucket not in self.spatial_filter:
                self.spatial_filter.add(bucket)
                self.all_historical_points.append(pt)

    def _get_distance(self, p1, p2):
        return math.sqrt((p1[0] - p2[0])**2 + (p1[1] - p2[1])**2)

    def _simple_cluster(self, points, eps):
        clusters = []
        visited = set()
        for i, p1 in enumerate(points):
            if i in visited: continue
            current_cluster = [p1]
            visited.add(i)
            to_process = [p1]
            while to_process:
                cp = to_process.pop(0)
                for j, p2 in enumerate(points):
                    if j not in visited:
                        if abs(cp[0] - p2[0]) <= eps and abs(cp[1] - p2[1]) <= eps:
                            if self._get_distance(cp, p2) <= eps:
                                visited.add(j)
                                current_cluster.append(p2)
                                to_process.append(p2)
            clusters.append(current_cluster)
        return clusters
    
    def _merge_clusters_edge_to_edge(self, clusters, gap_threshold=10.0):
        if not clusters: return []
        n = len(clusters)
        parent = list(range(n))
        def find(i):
            if parent[i] == i: return i
            parent[i] = find(parent[i])
            return parent[i]
        def union(i, j):
            root_i, root_j = find(i), find(j)
            if root_i != root_j: parent[root_i] = root_j
        for i in range(n):
            for j in range(i + 1, n):
                merged = False
                for p_i in clusters[i]:
                    for p_j in clusters[j]:
                        if self._get_distance(p_i, p_j) <= gap_threshold:
                            union(i, j)
                            merged = True
                            break
                    if merged: break
        new_groups = {}
        for i in range(n):
            root = find(i)
            if root not in new_groups: new_groups[root] = []
            new_groups[root].extend(clusters[i])
        return list(new_groups.values())

    def process_and_evaluate_blocks(self) -> list[VerifiedBlock]:
        if not self.all_historical_points:
            return []

        raw_clusters = self._simple_cluster(self.all_historical_points, eps=5.1)
        final_clusters = self._merge_clusters_edge_to_edge(raw_clusters, gap_threshold=10.0)

        new_reports = []

        for cluster in final_clusters:
            if len(cluster) < self.min_points_for_certainty:
                continue

            xs, ys = [p[0] for p in cluster], [p[1] for p in cluster]
            width, length = max(xs) - min(xs), max(ys) - min(ys)
            estimated_size = max(width, length)
            center = (sum(xs)/len(xs), sum(ys)/len(ys))

            # Determine Object Type
            if 1.5 <= estimated_size < 4.0:
                obj_type = CellType.SAMPLE_3X3
            elif 4.0 <= estimated_size < 9.0:
                obj_type = CellType.SAMPLE_6X6
            elif estimated_size >= 15.0:
                obj_type = CellType.OBSTACLE_LARGE
            else:
                obj_type = CellType.OBSTACLE

            match_index = -1
            for idx, reported in enumerate(self.reported_history):
                if self._get_distance(center, reported['coords']) < 10.0:
                    match_index = idx
                    break
            
            if match_index == -1:
                # BRAND NEW BLOCK
                self.reported_history.append({'coords': center, 'type': obj_type})
                block = VerifiedBlock(center, cluster, width, length, estimated_size, obj_type, len(cluster), UpdateStatus.NEW)
                self._send_formatted_message(block)
                new_reports.append(block)
            else:
                # EXISTING BLOCK: Check for Upgrade
                if self.reported_history[match_index]['type'] != obj_type:
                    old_type = self.reported_history[match_index]['type']
                    self.reported_history[match_index]['type'] = obj_type
                    self.reported_history[match_index]['coords'] = center 
                    
                    block = VerifiedBlock(center, cluster, width, length, estimated_size, obj_type, len(cluster), UpdateStatus.UPGRADE)
                    self._send_formatted_message(block, old_type)
                    new_reports.append(block)

        return new_reports

    def _send_formatted_message(self, block: VerifiedBlock, old_type: CellType = None):
        """
        Main messaging logic integrated into the class.
        """
        if block.status == UpdateStatus.NEW:
            print(f"--- MESSAGE SENT: NEW OBJECT DETECTED ---")
            print(f"Type: {block.object_type.value.upper()}")
            print(f"Location: ({block.coords[0]:.1f}, {block.coords[1]:.1f})")
        
        elif block.status == UpdateStatus.UPGRADE:
            print(f"--- MESSAGE SENT: OBJECT UPGRADED ---")
            print(f"Status Change: {old_type.value.upper()} -> {block.object_type.value.upper()}")
            print(f"New Size: {block.estimated_size:.1f}cm")
            print(f"Location: ({block.coords[0]:.1f}, {block.coords[1]:.1f})\n")

        self._send_to_visualizer(block, old_type)

    def _send_to_visualizer(self, block: VerifiedBlock, old_type: CellType = None):
        """Forward a confirmed/upgraded block to the Unity visualizer.

        Mirrors the map-event schema the visualizer already understands: a
        `status` tag (NEW_CONFIRMED / UPGRADED), the object `type`, its centre
        `x`/`y` in world units and the estimated `size` in cm. Upgrades also
        carry the previous `old_type` so the visualizer can recolour in place.
        No-op when no visualizer was wired in.
        """
        if self.visualizer is None:
            return

        msg = {
            "status": block.status.value,
            "type":   block.object_type.value,
            "x":      round(float(block.coords[0]), 2),
            "y":      round(float(block.coords[1]), 2),
            "size":   round(float(block.estimated_size), 2),
        }
        if old_type is not None:
            msg["old_type"] = old_type.value

        try:
            self.visualizer.send_json(msg)
        except Exception as e:
            debug(f"[cluster] visualizer send failed: {e}")


# --- TESTING THE IMPLEMENTATION ---
if __name__ == "__main__":
    acc = GlobalPointAccumulator(min_points_for_certainty=10)

    test_data = [
        # 3x3 Block (Points 1-11)
        (10.0, 10.0), (10.5, 10.0), (11.0, 10.0), (11.5, 10.0), (12.0, 10.0),
        (10.0, 12.0), (10.5, 12.0), (11.0, 12.0), (11.5, 12.0), (12.0, 12.0), # (Points 1-10)
        (11.0, 11.0), # Point 11
        # 6x6 Block (first half)
        (53.3, 55.9), (55.1, 55.1), (50.0, 52.0), (55.0, 50.0), (52.5, 53.0), (54.0, 54.0),
        # Mountain points (Points first half)
        (200.0, 200.0), (203.0, 200.0), (206.0, 200.0), (209.0, 200.0), (212.0, 200.0),
        (215.0, 200.0), (218.0, 200.0), (221.0, 200.0),  

        # 6x6 Block(second half)
        (50.1, 50.2), (51.5, 50.8), (53.2, 51.1), (55.8, 52.4), (50.5, 55.5), (51.2, 54.2),
        

        # Mountain points (Points second half)
        (200.0, 210.0), (200.0, 215.0), (200.0, 220.0), (200.0, 225.0), (225.0, 205.0), 
        (225.0, 215.0), (225.0, 225.0), (210.0, 210.0), (215.0, 215.0), (220.0, 220.0),(225.0, 200.0), (200.0, 205.0),

        # Make 3x3 to 6x6
        (14.0, 10.0), (14.5, 10.0), (11.0, 14.0)

    ]

    print("Starting simulation...\n")
    for point in test_data:
        acc.add_ready_coordinates([point])
        # This call now handles the messaging internally
        acc.process_and_evaluate_blocks()

    print("Simulation finished.")