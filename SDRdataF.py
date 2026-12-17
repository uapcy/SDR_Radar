# SDRdataF.py

import socket
import json
import os
from datetime import datetime

# === CONFIGURATION ===
HOST, PORT = "127.0.0.1", 5054
RECORDINGS_DIR = "recordings"

def save_event(event_data_str):
    """Saves the received event data string to a file."""
    try:
        os.makedirs(RECORDINGS_DIR, exist_ok=True)
        now = datetime.now().strftime("%Y%m%d_%H%M%S")
        path = os.path.join(RECORDINGS_DIR, f"event_{now}.json")

        # The data is already a JSON array string.
        # For pretty printing in the saved file, we load and dump it again.
        parsed_json = json.loads(event_data_str)
        num_frames = len(parsed_json)
        
        print(f"\n[EVENT RECEIVED] Event with {num_frames} frames.")
        
        with open(path, "w") as f:
            # Save as indented JSON for readability
            json.dump(parsed_json, f, indent=2) 
            
        print(f"[SUCCESS] Saved event to {os.path.abspath(path)}\n")

    except json.JSONDecodeError:
        print("[ERROR] Received data was not valid JSON.")
    except Exception as e:
        print(f"[CRITICAL] Save failed: {str(e)}")

def main():
    print("=== SDR Event Receiver (SDRdataF.py) ===")
    print(f"Listening for complete event data on {HOST}:{PORT}...")
    
    # Ensure recordings directory exists at startup
    os.makedirs(RECORDINGS_DIR, exist_ok=True)

    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as server_sock:
        # Allow the port to be reused quickly after the script closes
        server_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        server_sock.bind((HOST, PORT))
        server_sock.listen()

        while True:
            try:
                conn, addr = server_sock.accept()
                with conn:
                    print(f"[CONNECTED] Incoming event from {addr}")
                    
                    # Receive all data from the single transmission
                    fragments = []
                    while True:
                        chunk = conn.recv(4096)
                        if not chunk:
                            break
                        fragments.append(chunk)
                    
                    # Join the fragments and decode
                    event_data = b''.join(fragments).decode('utf-8')
                    print(f"Received {len(event_data)} bytes of event data.")
                    
                    if event_data:
                        save_event(event_data)

            except KeyboardInterrupt:
                print("\nShutting down server.")
                break
            except Exception as e:
                print(f"[ERROR] An error occurred: {e}")

if __name__ == "__main__":
    main()