"""The button "Load the program": finds the board on the USB cable, writes the machine's program on it, reads back the name and
password of its Wi-Fi. One JSON line for each stage, for the app.   uv run python -m forge.flash <machine>"""
from __future__ import annotations
import glob, json, os, re, select, subprocess, sys, termios, time, tty
from . import firmware as fw, tools
from .assembly import load

MAKERS = {"303a", "2886", "239a", "10c4", "1a86", "0403"}      # USB numbers of Espressif, Seeed, Adafruit and the three usual converter chips
NO_BOARD = ("No board found. Is the USB cable plugged in at both ends? Some cables only charge: try another one. Still nothing: hold the small "
            "button marked B or BOOT on the board, pull the cable out and push it in again, let the button go, and press Load the program again.")


def say(stage, state, text, **k): print(json.dumps(dict(stage=stage, state=state, text=text, **k)), flush=True)


def ports():
    """USB ports with a board of a known maker."""
    r = fw._cli("board", "list", "--format", "json"); out = []
    for p in (json.loads(r.stdout or "{}") or {}).get("detected_ports") or []:
        a, v = p["port"].get("address", ""), str((p["port"].get("properties") or {}).get("vid", "")).lower().replace("0x", "")
        if v in MAKERS or re.search(r"ttyACM|ttyUSB", a): out.append(a)
    return out


def wifi_of(port, seconds=25):
    """Ask the program over the cable; the port vanishes for a moment when the board restarts."""
    end = time.time() + seconds
    while time.time() < end:
        f = None
        try:
            f = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK); tty.setraw(f); a = termios.tcgetattr(f); a[4] = a[5] = termios.B115200; termios.tcsetattr(f, termios.TCSANOW, a)
            for _ in range(4):
                os.write(f, b"wifi\n"); buf = b""; t = time.time() + 1.5
                while time.time() < t:
                    if select.select([f], [], [], .2)[0]: buf += os.read(f, 4096)
                    m = re.search(rb"(\S+) (\S+) http://[\d.]+", buf)
                    if m: return m[1].decode(), m[2].decode()
        except OSError: time.sleep(.6)
        finally:
            if f is not None: os.close(f)
    return None


def main(name):
    m = load(name)
    if not tools.find("arduino-cli"): return say("tool", "fail", "One free program is missing. Open Terminal, paste this line and press Enter: brew install arduino-cli   Then press the button again.")
    have = fw._cli("core", "list", "--format", "json").stdout
    if "esp32:esp32" not in have:
        say("tool", "start", "Getting the tools for this board. Only the first time, about ten minutes"); url = "https://espressif.github.io/arduino-esp32/package_esp32_index.json"
        fw._cli("core", "update-index", "--additional-urls", url); r = fw._cli("core", "install", f"esp32:esp32@{fw.CORE}", "--additional-urls", url)
        if r.returncode: return say("tool", "fail", "The tools could not be fetched. Is this computer online? " + r.stderr[-200:])
        say("tool", "ok", "The tools for this board are here")
    say("port", "start", "Looking for the board"); p = ports()
    if not p: return say("port", "fail", NO_BOARD)
    if len(p) > 1: return say("port", "fail", f"There are {len(p)} boards on this computer. Unplug the others, so that the program goes to the right one.")
    say("port", "ok", "Found the board"); say("load", "start", "Writing the program. The first time takes a few minutes. Leave the cable in")
    r = subprocess.run([sys.executable, "-m", "forge.firmware", name, "--upload", p[0]], cwd=fw.ROOT, capture_output=True, text=True)
    if r.returncode:
        say("load", "fail", "The program did not go in. Hold the small button marked B or BOOT, pull the cable out and push it in again, let the button go, and press Load the program again.")
        return say("log", "log", (r.stdout + r.stderr)[-400:])
    say("load", "ok", "The program is on the board")
    if m.meta.get("sketch"): return say("wifi", "ok", "Pull the cable out. Its Wi-Fi is Sesame-Controller, the password is 12345678.")
    if "rig" in m.meta: return say("wifi", "ok", "Pull the cable out. Its Wi-Fi begins with Orbit- and needs no password.")
    say("wifi", "start", "Asking for the name of its Wi-Fi"); now = [x for x in glob.glob("/dev/cu.usb*") + glob.glob("/dev/ttyACM*") + glob.glob("/dev/ttyUSB*")]; w = wifi_of(p[0] if p[0] in now or not now else now[0])
    if not w: return say("wifi", "warn", "The program is on the board, but it did not tell its Wi-Fi name. Pull the cable out, push it in again and press the button once more.")
    say("wifi", "ok", "Write these two down, the name and the password of its Wi-Fi. Then pull the cable out.", wifi=dict(name=w[0], password=w[1]))


if __name__ == "__main__":
    try: main(sys.argv[1])
    except Exception as e: say("load", "fail", f"That broke: {type(e).__name__}: {str(e)[:200]}"); sys.exit(1)
    finally: say("done", "ok", "")
