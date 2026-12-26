#!/usr/bin/env python3
"""Serves the Forge app on this computer only. Standard library, no install.

    python3 app/server.py [--port 5170] [--open]

GET  /                      the built app (app/dist)
GET  /api/machines          every folder in machines/ that has something in build/
GET  /m/<name>/<file>       a file from machines/<name>/build
POST /api/idea {"idea":..}  starts forge.make and streams its JSON lines; GET re-attaches; DELETE stops it
POST /api/flash {"machine":..}  starts forge.flash, which loads the program on the board at the USB cable, and streams its lines"""
from __future__ import annotations
import argparse, json, mimetypes, os, re, signal, subprocess, sys, threading, time, webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import unquote, urlsplit

ROOT = Path(__file__).resolve().parent.parent
DIST = Path(os.environ.get("FORGE_DIST") or ROOT / "app/dist")      # tests can serve another build beside the one in use
MACHINES = [ROOT / "machines"] + [Path(p).resolve() for p in os.environ.get("FORGE_MACHINES", "").split(":") if p]
MAKE = json.loads(os.environ["FORGE_MAKE"]) if os.environ.get("FORGE_MAKE") else ["uv", "run", "python", "-m", "forge.make"]
FLASH = json.loads(os.environ["FORGE_FLASH"]) if os.environ.get("FORGE_FLASH") else ["uv", "run", "python", "-m", "forge.flash"]
NAME = re.compile(r"[A-Za-z0-9_][A-Za-z0-9_-]{0,60}")
TYPES = {".js": "text/javascript", ".mjs": "text/javascript", ".wasm": "application/wasm", ".glb": "model/gltf-binary", ".json": "application/json",
         ".xml": "text/xml", ".woff2": "font/woff2", ".html": "text/html; charset=utf-8", ".css": "text/css"}
CSP = ("default-src 'self'; script-src 'self' 'wasm-unsafe-eval' 'unsafe-eval'; style-src 'self' 'unsafe-inline'; img-src 'self' data: blob:; "
       "connect-src 'self' blob: data:; worker-src 'self' blob:; frame-ancestors 'none'; base-uri 'none'; form-action 'none'")
MAX_IDEA = 2000


def build_of(name):
    if not NAME.fullmatch(name): return None
    return next((r / name / "build" for r in MACHINES if (r / name / "build").is_dir()), None)


def machines():
    out = []
    for root in MACHINES:
        for d in sorted(p for p in root.iterdir() if p.is_dir()) if root.is_dir() else []:
            b = d / "build"
            if not NAME.fullmatch(d.name) or not b.is_dir(): continue
            files = {f.name: f.stat().st_mtime_ns // 1_000_000 for f in b.iterdir() if f.is_file()}
            if not files: continue
            if (p := b / "print/print.json").is_file(): files["print/print.json"] = p.stat().st_mtime_ns // 1_000_000
            one = dict(name=d.name, title=d.name.replace("_", " ").title(), blurb="", files=files, guide=(b / "guide/index.html").is_file(), pdf=(b / "guide/guide.pdf").is_file(), made=max(files.values()), thumb=files.get("thumb.png", 0), pictures=sorted(int(p.stem[5:]) for p in (b / "guide").glob("step_*.png") if p.stem[5:].isdigit()), drawings=sorted(int(p.stem[5:]) for p in (b / "guide").glob("step_*.svg") if p.stem[5:].isdigit()))
            try:
                j = json.loads((b / "machine.json").read_text()); one.update(title=j.get("title") or one["title"], blurb=j.get("blurb") or "", items=len(j.get("items", [])), screws=sum(1 for x in j.get("items", []) if x.get("kind") == "screw"), motors=sum(1 for x in j.get("joints", []) if x.get("servo")))
            except (OSError, ValueError): pass
            out.append(one)
    return out


class Job:
    """One idea at a time. Lines are kept, so a reloaded page can pick the job up again."""
    def __init__(self, idea, cmd=None):
        self.idea, self.lines, self.over, self.cv, self.t0 = idea, [], False, threading.Condition(), time.time()
        # the idea is one argument, never part of a shell line; leading dashes would read as options
        self.p = subprocess.Popen([*(cmd or MAKE), idea], cwd=ROOT, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, errors="replace", start_new_session=True)
        self.add(dict(stage="job", state="start", text=idea)); threading.Thread(target=self.read, daemon=True).start()

    def add(self, d):
        with self.cv: self.lines.append(json.dumps({**d, "t": round(time.time() - self.t0, 1)})); self.cv.notify_all()

    def read(self):
        done = False
        for l in self.p.stdout:
            l = l.strip()
            if not l: continue
            try: d = json.loads(l); d = d if isinstance(d, dict) and "stage" in d else dict(stage="log", state="log", text=l[:500])
            except ValueError: d = dict(stage="log", state="log", text=l[:500])
            done |= d["stage"] == "done"; self.add(d)
        code = self.p.wait()
        if not done: self.add(dict(stage="done", state="fail", machine=None, text="Stopped." if code < 0 else f"The forge ended early (code {code}). The last lines say why."))
        with self.cv: self.over = True; self.cv.notify_all()

    def stop(self):
        if self.p.poll() is None:
            try: os.killpg(self.p.pid, signal.SIGTERM)
            except ProcessLookupError: pass

    def stream(self):
        k = 0
        while True:
            with self.cv:
                if k >= len(self.lines) and not self.over: self.cv.wait(5)
                new, over = self.lines[k:], self.over
            k += len(new)
            if new: yield "\n".join(new) + "\n"
            elif over: return
            else: yield "\n"        # keeps the connection honest: a closed page ends this loop


JOB: Job | None = None
LOADER: Job | None = None
LOCK = threading.Lock()


class H(BaseHTTPRequestHandler):
    server_version, sys_version, protocol_version = "Forge", "", "HTTP/1.1"
    def log_message(self, *a): pass

    def allowed(self):
        """Only this page may talk to us: the Host stops DNS rebinding, the Origin stops other sites."""
        port = self.server.server_address[1]; hosts = {f"127.0.0.1:{port}", f"localhost:{port}"}
        o = self.headers.get("Origin")
        if self.headers.get("Host") not in hosts: return False
        if o is None: return self.command in ("GET", "HEAD") and self.headers.get("Sec-Fetch-Site", "none") in ("none", "same-origin")
        return o in {"http://" + h for h in hosts}

    def send(self, code, body=b"", kind="application/json", **h):
        if not isinstance(body, bytes): body = json.dumps(body).encode()
        self.send_response(code); self.head(kind, h); self.send_header("Content-Length", str(len(body))); self.end_headers()
        if self.command != "HEAD": self.wfile.write(body)

    def head(self, kind, h):
        self.send_header("Content-Type", kind); self.send_header("X-Content-Type-Options", "nosniff"); self.send_header("Referrer-Policy", "no-referrer")
        self.send_header("Content-Security-Policy", CSP); self.send_header("Cross-Origin-Resource-Policy", "same-origin")
        for k, v in {"Cache-Control": "no-cache", **{k.replace("_", "-"): v for k, v in h.items()}}.items(): self.send_header(k, v)

    def file(self, base, rel, **h):
        try: p = (base / rel).resolve(); ok = p.is_relative_to(base.resolve()) and p.is_file()
        except (OSError, ValueError): ok = False
        if not ok: return self.send(404, dict(error="not found"))
        self.send(200, p.read_bytes(), TYPES.get(p.suffix, mimetypes.guess_type(p.name)[0] or "application/octet-stream"), **h)

    def do_GET(self):
        if not self.allowed(): return self.send(403, dict(error="this server only answers its own page"))
        path = unquote(urlsplit(self.path).path)
        if path == "/api/machines": return self.send(200, machines())
        if path == "/api/idea": return self.stream(JOB) if JOB else self.send(204)
        if path == "/api/state": return self.send(200, dict(running=bool(JOB and not JOB.over), idea=JOB.idea if JOB else None))
        if path.startswith("/m/"):
            _, _, name, *rest = path.split("/"); b = build_of(name)
            if b and rest: return self.file(b, "/".join(rest))
            if rest and rest[-1].endswith(".html"): return self.send(404, b"<!doctype html><meta charset=utf-8><title>Not found</title><body style='font:18px system-ui;margin:15vh auto;max-width:30em'><h1>There is no robot with this name</h1><p><a href='/'>Open the forge</a> and pick one from the list.", "text/html; charset=utf-8")
            return self.send(404, dict(error="no such machine"))
        if not DIST.is_dir(): return self.send(503, b"The app is not built yet: cd app && npm install && npm run build", "text/plain")
        self.file(DIST, path.lstrip("/") or "index.html", **({"Cache_Control": "max-age=31536000, immutable"} if path.startswith("/assets/") else {}))
    do_HEAD = do_GET

    def do_POST(self):
        global JOB, LOADER
        if not self.allowed(): return self.refuse(403, "this server only answers its own page")
        path = urlsplit(self.path).path
        if path not in ("/api/idea", "/api/flash"): return self.refuse(404, "not found")
        try: n = int(self.headers.get("Content-Length", 0))
        except ValueError: n = -1
        if not 0 < n <= 20000: return self.refuse(413, "too long")
        if not self.headers.get("Content-Type", "").startswith("application/json"): return self.refuse(415, "send JSON")
        body = self.rfile.read(n); self.eaten = True
        if path == "/api/flash":
            try: name = json.loads(body)["machine"]; assert isinstance(name, str) and build_of(name)
            except Exception: return self.refuse(400, "no such machine")
            with LOCK:
                if LOADER and not LOADER.over: return self.refuse(409, "a program is being loaded already")
                try: LOADER = job = Job(name, FLASH)
                except OSError as e: return self.refuse(500, f"could not start: {e}")
            return self.stream(job)
        try: idea = json.loads(body)["idea"]; assert isinstance(idea, str)
        except Exception: return self.refuse(400, "send {\"idea\": \"...\"}")
        idea = re.sub(r"[\x00-\x1f\x7f]+", " ", idea).strip().lstrip("-").strip()[:MAX_IDEA]
        if len(idea) < 3: return self.refuse(400, "say a little more")
        with LOCK:
            if JOB and not JOB.over: return self.refuse(409, "the forge is already working on an idea")
            try: JOB = job = Job(idea)
            except OSError as e: return self.refuse(500, f"could not start the forge: {e}")
        self.stream(job)

    def do_DELETE(self):
        if not self.allowed(): return self.refuse(403, "this server only answers its own page")
        if JOB: JOB.stop()
        self.send(200, dict(stopped=True))

    def refuse(self, code, why):
        try: left = min(int(self.headers.get("Content-Length", 0)), 1 << 16) if not getattr(self, "eaten", False) else 0
        except ValueError: left = 0
        if left > 0: self.connection.settimeout(2)
        try: self.rfile.read(left) if left > 0 else None      # closing on unread bytes would reset the line before the answer arrives
        except OSError: pass
        self.close_connection = True; self.send(code, dict(error=why))

    def stream(self, job):
        self.send_response(200); self.head("application/x-ndjson", {}); self.send_header("Transfer-Encoding", "chunked"); self.end_headers()
        try:
            for s in job.stream(): b = s.encode(); self.wfile.write(b"%x\r\n%s\r\n" % (len(b), b)); self.wfile.flush()
            self.wfile.write(b"0\r\n\r\n")
        except (BrokenPipeError, ConnectionResetError): self.close_connection = True


class Server(ThreadingHTTPServer):
    daemon_threads = True
    def handle_error(self, request, client_address):
        if not isinstance(sys.exc_info()[1], (BrokenPipeError, ConnectionResetError)): super().handle_error(request, client_address)


def main():
    a = argparse.ArgumentParser(); a.add_argument("--port", type=int, default=5170); a.add_argument("--open", action="store_true"); o = a.parse_args()
    for port in range(o.port, 5175) if o.open else [o.port]:
        try: s = Server(("127.0.0.1", port), H); break
        except OSError: continue
    else: sys.exit("Ports 5170 to 5174 are all in use. Close another Forge window and try again.")
    url = f"http://127.0.0.1:{port}/"; print("Forge is open at", url, "\nClose this window to stop it.", flush=True)
    if o.open: threading.Timer(.3, webbrowser.open, [url]).start()
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(0)); signal.signal(signal.SIGHUP, lambda *_: sys.exit(0))
    try: s.serve_forever()
    except KeyboardInterrupt: pass
    finally:
        if JOB: JOB.stop()
        if LOADER: LOADER.stop()


if __name__ == "__main__": main()
