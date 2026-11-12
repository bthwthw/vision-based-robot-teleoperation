import json
import re
import urllib.error
import urllib.parse
import urllib.request


class RwsError(Exception):
    pass


def error_text(raw):
    code = re.search(r'class="code"[^>]*>(.*?)</span>', raw, re.S)
    msg = re.search(r'class="msg"[^>]*>(.*?)</span>', raw, re.S)
    if code or msg:
        return " ".join(x.group(1).strip() for x in (code, msg) if x)[:220]
    return re.sub(r"<[^>]+>", " ", raw).strip()[:160]


class RwsClient:
    def __init__(self, host="127.0.0.1", port=80, user="Default User", pwd="robotics", timeout=2.0):
        self.base = f"http://{host}:{port}"
        self.timeout = timeout
        pm = urllib.request.HTTPPasswordMgrWithDefaultRealm()
        pm.add_password(None, self.base, user, pwd)
        self.opener = urllib.request.build_opener(urllib.request.HTTPDigestAuthHandler(pm),
                                                  urllib.request.HTTPCookieProcessor())

    def _request(self, path, data=None):
        url = path if path.startswith("http") else self.base + path
        body = None if data is None else urllib.parse.urlencode(data).encode()
        req = urllib.request.Request(url, data=body, method="POST" if body is not None else "GET")
        if body is not None:
            req.add_header("Content-Type", "application/x-www-form-urlencoded")
        try:
            with self.opener.open(req, timeout=self.timeout) as r:
                return r.status, r.read().decode("utf-8", "replace")
        except urllib.error.HTTPError as e:
            return e.code, e.read().decode("utf-8", "replace")
        except (urllib.error.URLError, OSError) as e:
            raise RwsError(f"connection failed: {e}")

    def _get_json(self, path):
        status, raw = self._request(path)
        if status != 200:
            raise RwsError(f"GET {path} -> {status}")
        return json.loads(raw)

    @staticmethod
    def _states(j):
        return j.get("_embedded", {}).get("_state", [])

    def ctrl_state(self):
        return self._states(self._get_json("/rw/panel/ctrlstate?json=1"))[0]["ctrlstate"]

    def op_mode(self):
        return self._states(self._get_json("/rw/panel/opmode?json=1"))[0]["opmode"]

    def elog(self, limit=20):
        j = self._get_json(f"/rw/elog/0?lang=en&limit={limit}&json=1")
        out = []
        for m in self._states(j):
            try:
                out.append({"id": int(m["_title"].rsplit("/", 1)[1]), "msgtype": int(m["msgtype"]),
                            "code": m["code"], "title": m["title"], "tstamp": m.get("tstamp", "")})
            except (KeyError, ValueError, IndexError):
                continue
        return out

    def resolve_signal(self, name):
        status, raw = self._request(f"/rw/iosystem/signals/{name}?json=1")
        if status == 200:
            for s in self._states(json.loads(raw)):
                if s.get("name") == name:
                    return f"/rw/iosystem/signals/{name}"
        url = "/rw/iosystem/signals?json=1"
        for _ in range(30):
            j = self._get_json(url)
            base = j.get("_links", {}).get("base", {}).get("href", self.base + "/rw/iosystem/")
            for s in self._states(j):
                if s.get("name") == name:
                    href = s["_links"]["self"]["href"].split("?")[0]
                    return urllib.parse.urljoin(base, href).replace(self.base, "")
            nxt = j.get("_links", {}).get("next", {}).get("href")
            if not nxt:
                break
            url = urllib.parse.urljoin(base, nxt)
        raise RwsError(f"signal '{name}' not found")

    def get_signal(self, path):
        for s in self._states(self._get_json(path + "?json=1")):
            if "lvalue" in s:
                return int(float(s["lvalue"]))
        raise RwsError("signal value missing")

    def set_signal(self, path, value):
        status, raw = self._request(path + "?action=set", {"lvalue": int(value)})
        if status not in (200, 204):
            detail = error_text(raw)
            hint = " | likely: signal Access Level is not All" if status == 500 and "iosystem" in detail else ""
            raise RwsError(f"set {path} -> {status}: {detail}{hint}")