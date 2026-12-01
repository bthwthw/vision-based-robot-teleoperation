
# Robot configuration: ABB IRB1200 real robot

ROBOT_IP = "192.168.125.1"
PC_EGM_IP = "192.168.125.5"
EGM_PORT = 6510

TOOL_NAME = "telePointer"
WORKOBJECT = "wobj0"

# Real home (degrees)
HOME_JOINTS_DEG = [
    1.00906,
    16.6521,
    32.7461,
    2.10562,
    39.6941,
    -1.63639,
]

# Calibrated tool transform relative to flange
TOOL_OFFSET_MM = [-1.92697, -4.78986, 166.486]
TOOL_QUAT_WXYZ = [1.0, 0.0, 0.0, 0.0]

# Initial reference only, not a permanent motion target
HOME_TCP_MM = [459.621, 9.11346, 264.751]
HOME_TCP_QUAT_WXYZ = [
    0.00795967,
    -0.00902352,
    0.999858,
    0.0117981,
]
