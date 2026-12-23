"""The forge. manifold3d starts one busy thread per processor core for small jobs; on a shared Linux computer that costs far more
than it gains, so its thread pool is started while this process may only see one core. RF_CORES=0 leaves it alone."""
import os, random


def _calm(n):
    try:
        mine = os.sched_getaffinity(0)
        if len(mine) <= n: return
        os.sched_setaffinity(0, set(random.sample(sorted(mine), n)))
        try:
            import manifold3d as mf
            a = mf.Manifold.sphere(10, 128); (a - a.translate((3, 0, 0))).volume()
        finally:
            for t in os.listdir("/proc/self/task"):
                try: os.sched_setaffinity(int(t), mine)
                except OSError: pass
    except (AttributeError, ImportError, OSError): pass         # macOS has no such call and no such trouble


if hasattr(os, "sched_setaffinity") and os.environ.get("RF_CORES") != "0": _calm(int(os.environ.get("RF_CORES", 1)))
