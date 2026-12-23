r"""C3 online: is every shop link alive? ok = 2xx, blocked = the shop refuses robots (also when it says 200 but sends a robot page) or the network failed, dead = 404/410 or no such host.
Dead main links fail. Dead alternatives and blocked pages are only printed: open those by hand."""
import concurrent.futures as cf, pathlib, re, socket, sys, urllib.error, urllib.request
from urllib.parse import urlparse
import yaml

PROBE = "https://github.com"
PARTS = pathlib.Path(__file__).resolve().parent.parent / "parts"


ROBOT = re.compile(r"captcha|robot or human|continue shopping|just a moment|verify you are|automated access", re.I)


def classify(body, status=200):
    """A real shop page is big; a robot page is small and says so."""
    if len(body) < 15_000 and (len(body) < 200 or ROBOT.search(body)): return "blocked", "robot page"
    return "ok", status


def state(url):
    req = urllib.request.Request(url, headers={"User-Agent": "link-check/1.0", "Accept": "text/html,*/*"})
    try:
        with urllib.request.urlopen(req, timeout=20) as r: return classify(r.read(400_000).decode("utf8", "replace"), r.status)
    except urllib.error.HTTPError as e: return ("dead" if e.code in (404, 410) else "blocked"), e.code
    except urllib.error.URLError as e:
        gone = isinstance(e.reason, socket.gaierror) and url != PROBE and state(PROBE)[0] == "ok"   # not our own network dropping
        return ("dead" if gone else "blocked"), type(e.reason).__name__
    except Exception as e: return "blocked", type(e).__name__


def main():
    if classify("<html>Enter the CAPTCHA</html>" + " " * 300)[0] != "blocked": print("a robot page is not seen: check is blind"); return 1
    if state(PROBE)[0] != "ok": print("no network: nothing was checked"); return 1
    if state("https://no-such-shop.invalid")[0] != "dead": print("a missing host is not seen as dead: check is blind"); return 1
    if state(PROBE + "/robot-forge-check/no-such-page")[0] != "dead": print("a missing page is not seen as dead: check is blind"); return 1
    jobs = {}
    for f in sorted(PARTS.glob("*.yaml")):
        r = yaml.safe_load(f.read_text())
        if r["link"]: jobs.setdefault(r["link"], ("main", []))[1].append(r["id"])
        for u in r["alt_links"]: jobs.setdefault(u, ("alt", []))[1].append(r["id"])
    with cf.ThreadPoolExecutor(8) as ex: res = dict(zip(jobs, ex.map(state, jobs)))
    n = {"ok": 0, "blocked": 0, "dead": 0}; bad = 0
    for u, (kind, ids) in jobs.items():
        s, why = res[u]; n[s] += 1; bad += s == "dead" and kind == "main"
        if s != "ok": print(f"{s:8s}{kind:5s}{str(why):14s}{','.join(ids)[:40]:42s}{urlparse(u).netloc}{urlparse(u).path[:60]}")
    print(f"{len(jobs)} links: {n['ok']} ok, {n['blocked']} blocked, {n['dead']} dead; dead main links: {bad}")
    return bool(bad)


if __name__ == "__main__": sys.exit(main())
