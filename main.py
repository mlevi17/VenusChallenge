import grid
import udp


def main():
    terrain = grid.Grid()
    simulator = udp.UDPClient(local_host="127.0.0.1", local_port=5005)
    print(f"Listening for simulator updates on {simulator.local_host}:{simulator.local_port}...")

    try:
        while True:
            msg = simulator.recv_json()
            if msg is None:
                continue
            packet, addr = msg
            if packet:
                packet_type = packet.get("type", "unknown")
                
                if packet_type == "hello":
                    print(f"[hello] from {simulator.remote_host}:{simulator.remote_port}", flush=True)
                    simulator.send_json({
                        "type": "command",
                        "action": "scan"
                    })
                elif packet_type == "busy":
                    scanData = packet.get("rays", [])
                    terrain.apply_scan(packet)
                    print(f"[busy] from {simulator.remote_host}:{simulator.remote_port}", flush=True)
                elif packet_type == "blocked":
                    scanData = packet.get("rays", [])
                    #process scan data and update grid
                    print(f"[blocked] from {simulator.remote_host}:{simulator.remote_port}", flush=True)
                elif packet_type == "free":
                    scanData = packet.get("rays", [])
                    #process scan data and update grid
                    print(f"[free] from {simulator.remote_host}:{simulator.remote_port}", flush=True)
                    print()
                else:
                    print(f"[unknown] from {simulator.remote_host}:{simulator.remote_port} - {packet}", flush=True)
    except ValueError as err:
        print(err)         
    

if __name__ == "__main__":
    main()
