import grid
import udp


def main():
    grid = grid.Grid()
    simulator = udp.UDPClient(local_host="127.0.0.1", local_port=5005)
    print(f"Listening for simulator updates on {simulator.local_host}:{simulator.local_port}...")

    try:
        while True:
            update = simulator.recv_json()
            if update:
                print(f"Received update: {update}")
                simulator.send_text("test")
    except ValueError as err:
        print(err)         
    

if __name__ == "__main__":
    main()
