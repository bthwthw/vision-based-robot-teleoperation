"""
abb_connect_demo.py - minimal laptop -> ABB IRC5 connection over Robot Web Services (RobotWare 6).

READ-ONLY: it never writes variables or moves the robot, so it is safe to run at any time.

Setup:
  1. Ethernet cable from the laptop to the controller SERVICE port (X2).
  2. Laptop IP: automatic (DHCP) or static 192.168.125.x / 255.255.255.0. The controller is 192.168.125.1.
  3. pip install requests

Run:
  python tools/abb_connect_demo.py
  python tools/abb_connect_demo.py --ip 192.168.125.1 --tool ktool2 --wobj wobj0
  python tools/abb_connect_demo.py --var T_ROB1/LaserSeamTracking/gABStatus     # also read a RAPID variable
  python tools/abb_connect_demo.py --loop                                       # print the TCP pose continuously
"""

from __future__ import annotations

import argparse
import sys
import time
import xml.etree.ElementTree as ET

import requests
from requests.auth import HTTPDigestAuth

DEFAULT_IP = "192.168.125.5"
DEFAULT_USER = "Default User"        # ABB factory default login
DEFAULT_PASSWORD = "robotics"


class AbbRobot:
    """Tiny RWS client: HTTP GET with digest login; replies are XHTML with values in <span class="...">."""

    def __init__(self, ip=DEFAULT_IP, user=DEFAULT_USER, password=DEFAULT_PASSWORD, timeout_s=3.0):
        self.ip = ip
        self.timeout_s = timeout_s
        self.session = requests.Session()
        self.session.trust_env = False                    # ignore Windows proxy settings (they break RWS)
        self.session.auth = HTTPDigestAuth(user, password)
        self.session.headers["Accept"] = "application/xhtml+xml;v=2.0"

    def get(self, path: str) -> str:
        """GET http://<ip><path> and return the reply text; raises RuntimeError with a readable message."""
        url = f"http://{self.ip}{path}"
        try:
            r = self.session.get(url, timeout=self.timeout_s)
        except requests.Timeout:
            raise RuntimeError(f"Timeout: the controller at {self.ip} did not answer") from None
        except requests.RequestException as exc:
            raise RuntimeError(f"Cannot reach the controller at {self.ip}: {exc}") from None
        if r.status_code == 401:
            raise RuntimeError("Login failed (wrong user name / password)")
        if r.status_code == 404:
            raise RuntimeError(f"Not found: {path}")
        if r.status_code >= 400:
            raise RuntimeError(f"GET {path} -> HTTP {r.status_code}: {r.text[:200]}")
        return r.text

    def spans(self, path: str) -> dict[str, str]:
        """All <span class="name">value</span> of a reply as {name: value} (first occurrence wins)."""
        root = ET.fromstring(self.get(path))
        out: dict[str, str] = {}
        for el in root.iter():
            if el.tag.rsplit("}", 1)[-1].lower() == "span":
                for cls in el.attrib.get("class", "").split():
                    out.setdefault(cls, "".join(el.itertext()).strip())
        return out

    # ----- controller state -----
    def controller_state(self) -> str:      # 'motoron' / 'motoroff' / 'guardstop' / 'emergencystop' ...
        return self.spans("/rw/panel/ctrlstate").get("ctrlstate", "?")

    def op_mode(self) -> str:               # 'AUTO' / 'MANR' (manual reduced) / 'MANF' (manual full speed)
        return self.spans("/rw/panel/opmode").get("opmode", "?")

    def execution_state(self) -> str:       # 'running' / 'stopped'
        return self.spans("/rw/rapid/execution").get("ctrlexecstate", "?")

    def speed_ratio(self) -> str:           # FlexPendant speed override, %
        return self.spans("/rw/panel/speedratio").get("speedratio", "?")

    # ----- robot position -----
    def tcp_pose(self, tool="tool0", wobj="wobj0", coordinate="Base", mechunit="ROB_1") -> dict[str, float]:
        """TCP position (mm) + orientation quaternion (q1 = w) of `tool` in `wobj`."""
        s = self.spans(f"/rw/motionsystem/mechunits/{mechunit}/cartesian"
                       f"?coordinate={coordinate}&tool={tool}&wobj={wobj}")
        return {k: float(s[k]) for k in ("x", "y", "z", "q1", "q2", "q3", "q4")}

    def joints(self, mechunit="ROB_1") -> dict[str, float]:
        """Joint angles in degrees: rax_1 ... rax_6."""
        s = self.spans(f"/rw/motionsystem/mechunits/{mechunit}/jointtarget")
        return {k: float(s[k]) for k in ("rax_1", "rax_2", "rax_3", "rax_4", "rax_5", "rax_6")}

    # ----- RAPID variables -----
    def read_var(self, task: str, module: str, name: str) -> str:
        """Value as RAPID text, e.g. '12.5', 'TRUE', '"IDLE"'. The module must be loaded on the controller."""
        return self.spans(f"/rw/rapid/symbol/data/RAPID/{task}/{module}/{name}").get("value", "?")

    def close(self):
        self.session.close()


def main() -> int:
    p = argparse.ArgumentParser(description="Connect to an ABB IRC5 controller over RWS (read-only).")
    p.add_argument("--ip", default=DEFAULT_IP)
    p.add_argument("--user", default=DEFAULT_USER)
    p.add_argument("--password", default=DEFAULT_PASSWORD)
    p.add_argument("--tool", default="ktool2", help="RAPID tool name (default ktool2; tool0 = flange)")
    p.add_argument("--wobj", default="wobj0", help="RAPID work object name (default wobj0 = robot base)")
    p.add_argument("--var", help="also read a RAPID variable: TASK/MODULE/NAME")
    p.add_argument("--loop", action="store_true", help="print the TCP pose continuously (Ctrl+C to stop)")
    a = p.parse_args()

    robot = AbbRobot(a.ip, a.user, a.password)
    try:
        print(f"Connecting to {a.ip} ...")
        print(f"  controller : {robot.controller_state()}")
        print(f"  mode       : {robot.op_mode()}")
        print(f"  RAPID      : {robot.execution_state()}")
        print(f"  speed      : {robot.speed_ratio()} %")

        j = robot.joints()
        print("  joints     : " + "  ".join(f"{v:8.2f}" for v in j.values()) + "  deg")

        pose = robot.tcp_pose(a.tool, a.wobj)
        print(f"  TCP ({a.tool} in {a.wobj}): x={pose['x']:.2f}  y={pose['y']:.2f}  z={pose['z']:.2f} mm   "
              f"q=[{pose['q1']:.5f}, {pose['q2']:.5f}, {pose['q3']:.5f}, {pose['q4']:.5f}]")

        if a.var:
            task, module, name = a.var.split("/")
            print(f"  {a.var} = {robot.read_var(task, module, name)}")

        print("Connected OK.")

        while a.loop:
            t0 = time.perf_counter()
            pose = robot.tcp_pose(a.tool, a.wobj)
            ms = (time.perf_counter() - t0) * 1000
            print(f"\r  x={pose['x']:9.2f}  y={pose['y']:9.2f}  z={pose['z']:9.2f} mm   ({ms:5.1f} ms)   ",
                  end="", flush=True)
            time.sleep(0.05)
    except KeyboardInterrupt:
        print()
    except (RuntimeError, ET.ParseError, KeyError, ValueError) as exc:
        print(f"\nERROR: {exc}", file=sys.stderr)
        print("Check: cable in the service port, laptop IP 192.168.125.x, controller powered on, "
              "tool/wobj names exist in RAPID.", file=sys.stderr)
        return 1
    finally:
        robot.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
