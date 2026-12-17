import socket
HOST, PORT = '127.0.0.1', 5052
with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
    sock.connect((HOST, PORT))
    f = sock.makefile('r')
    for i in range(3):
        line = f.readline()
        print(f"\n--- PACKET {i+1} (LAST 400 CHARS) ---")
        print(line.strip()[-400:])