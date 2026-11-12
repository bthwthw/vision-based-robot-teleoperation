import argparse
import os
import sys
import urllib.error
import urllib.parse
import urllib.request

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from src.module_rws import RwsClient, RwsError

PORTS = (80, 8881, 8080)
PATHS = (
    "/rw/system?json=1",
    "/rw/panel/ctrlstate?json=1",
    "/rw/panel/opmode?json=1",
    "/rw/iosystem/signals?json=1",
    "/rw/elog/0?lang=en&json=1",
)


def fetch(opener, url):
    try:
        with opener.open(url, timeout=3.0) as r:
            return r.status, r.read().decode("utf-8", "replace")
    except urllib.error.HTTPError as e:
        return e.code, e.read().decode("utf-8", "replace")
    except Exception as e:
        return None, str(e)


def tools(client, a, log):
    if a.list:
        url = "/rw/iosystem/signals?json=1"
        n = 0
        for _ in range(60):
            j = client._get_json(url)
            base = j.get("_links", {}).get("base", {}).get("href", "")
            for s in client._states(j):
                n += 1
                href = s.get("_links", {}).get("self", {}).get("href", "").split("?")[0]
                log(f"  {s.get('name', '?'):28s} {s.get('type', '?'):3s} value={s.get('lvalue')}  {href}")
            nxt = j.get("_links", {}).get("next", {}).get("href")
            if not nxt:
                break
            url = urllib.parse.urljoin(base, nxt)
        log(f"\n{n} signals")
    if a.set:
        name, value = a.set[0], int(a.set[1])
        try:
            path = client.resolve_signal(name)
            log(f"  resolved: {path}")
            log(f"  before  : {client.get_signal(path)}")
            client.set_signal(path, value)
            log(f"  POST ok : lvalue={value}")
            log(f"  after   : {client.get_signal(path)}")
        except RwsError as e:
            log(f"  FAILED  : {e}")


def main():
    ap = argparse.ArgumentParser(description="Probe ABB Robot Web Services (RWS 1.0)")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--user", default="Default User")
    ap.add_argument("--pwd", default="robotics")
    ap.add_argument("--ports", type=int, nargs="+", default=list(PORTS))
    ap.add_argument("--out", default="rws_probe_out.txt")
    ap.add_argument("--list", action="store_true", help="list all I/O signals (name, type, value)")
    ap.add_argument("--set", nargs=2, metavar=("SIGNAL", "VALUE"), help="write a signal and read it back")
    a = ap.parse_args()

    lines = []

    def log(msg=""):
        print(msg)
        lines.append(msg)

    for port in a.ports:
        base = f"http://{a.host}:{port}"
        pm = urllib.request.HTTPPasswordMgrWithDefaultRealm()
        pm.add_password(None, base, a.user, a.pwd)
        opener = urllib.request.build_opener(urllib.request.HTTPDigestAuthHandler(pm), urllib.request.HTTPCookieProcessor())
        status, body = fetch(opener, base + PATHS[0])
        log(f"\n=== {base}  ->  {status}")
        if status is None:
            log(f"  no answer: {body[:120]}")
            continue
        if a.list or a.set:
            tools(RwsClient(a.host, port, a.user, a.pwd), a, log)
            break
        for path in PATHS:
            status, body = fetch(opener, base + path)
            log(f"\n--- GET {path}  [{status}]")
            log(body[:1800])
        break
    else:
        log("\nNo RWS found on the tested ports. Check option 616-1 PC Interface and the controller is running.")

    with open(a.out, "w", encoding="utf-8") as f:
        f.write("\n".join(lines))
    print(f"\n[INFO] Saved: {a.out}")


if __name__ == "__main__":
    main()