import socket

PC_IP = "192.168.125.5"
EGM_PORT = 6510

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.bind((PC_IP, EGM_PORT))
sock.settimeout(2.0)

print(f"Listening on {PC_IP}:{EGM_PORT}")

try:
    while True:
        try:
            data, addr = sock.recvfrom(4096)
            print(f"RX {len(data)} bytes from {addr}")
        except socket.timeout:
            print("Waiting for controller...")
except KeyboardInterrupt:
    pass
finally:
    sock.close()
