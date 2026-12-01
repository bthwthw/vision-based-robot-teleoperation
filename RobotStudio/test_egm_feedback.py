import socket
import egm_pb2

# 192.168.125.5 127.0.0.1
PC_IP = "127.0.0.1"
PORT = 6510

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.bind((PC_IP, PORT))
sock.settimeout(3.0)

print(f"EGM listening: {PC_IP}:{PORT}")

try:
    while True:
        try:
            data, addr = sock.recvfrom(4096)
        except socket.timeout:
            print("Waiting for EGM feedback...")
            continue

        robot = egm_pb2.EgmRobot()
        robot.ParseFromString(data)

        fb = robot.feedBack

        if fb.HasField("joints"):
            joints = list(fb.joints.joints)
            print("Joints (deg):", [round(v, 3) for v in joints])

        if fb.HasField("cartesian"):
            pose = fb.cartesian

            if pose.HasField("pos"):
                print(
                    "TCP (mm):",
                    round(pose.pos.x, 2),
                    round(pose.pos.y, 2),
                    round(pose.pos.z, 2)
                )

            if pose.HasField("orient"):
                q = pose.orient
                print(
                    "Quaternion (wxyz):",
                    round(q.u0, 5),
                    round(q.u1, 5),
                    round(q.u2, 5),
                    round(q.u3, 5)
                )

        print("---")

except KeyboardInterrupt:
    print("Stopped")

finally:
    sock.close()
