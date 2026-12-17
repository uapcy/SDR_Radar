import socket, json
s = socket.create_connection(('127.0.0.1', 5052))
f = s.makefile('r')
for _ in range(3):
    line = f.readline()
    if not line:
        break
    d = json.loads(line)
    print("=" * 60)
    print("frame keys:", list(d.keys()))
    for k in ("sdr1", "sdr2", "sdr3"):
        arr = d.get(k, [])
        if arr:
            print(f"\n{k} first target:")
            print(json.dumps(arr[0], indent=2))
            break
    break