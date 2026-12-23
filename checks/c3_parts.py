"""C3 offline: every parts/*.yaml is complete and says honestly how far it can be trusted.

`trust` is recomputed from the numeric sources: two origins within 0.3 mm of the record for EVERY fit-critical size
= two_sources_agree; any source more than 0.3 mm off = conflict; else one_source. A record may not claim another word."""
import copy, datetime, pathlib, sys, tempfile
from urllib.parse import urlparse
import yaml

ROOT = pathlib.Path(__file__).resolve().parent.parent
TOL = 0.3
KEYS = "id name category dims_mm fit_critical mass_g mass_basis electrical holes pins price_usd pack link link_checked alt_links sources assumed notes trust".split()
CATS = "servo motor mcu driver display sensor power battery mech bearing screw insert misc".split()
NEED = "mg90s esp32_s3_zero pca9685 oled_096_ssd1306 imu_mpu6050 buck_5v5a battery_2s charger_2s switch cap_1000uf screw_m2x6 screw_m2x8 screw_m2x10 screw_m25x6 screw_m3x8 screw_m3x10 screw_m3x12 screw_m3x16 screw_m3x20 nut_m3 insert_m3 silicone_foot stepper_28byj48 uln2003 nema17_pancake nema17 tmc2209 bearing_608 bt_shutter phone_generic omni_wheel_58 camera_90fps ball_200 ball_50 bec_8a buck_mini s2_mini battery_14500 screw_m2x5 screw_m25x5 usb_c_cable wire_22awg wire_30awg heat_shrink zip_ties xh254_pigtail charger_7v4_xh254".split()


def origin(url):
    """Who says so: the host, or owner/repo on GitHub."""
    u = urlparse(url); h = u.netloc.lower().removeprefix("www.")
    return h + "/" + "/".join(u.path.split("/")[1:3]) if h == "github.com" else h


def trust(r):
    worst = "two_sources_agree" if r["fit_critical"] else "one_source"   # nothing critical proves nothing
    for f in r["fit_critical"]:
        v = r["dims_mm"].get(f); src = r["sources"].get(f) or []
        if any(abs(s["value"] - v) > TOL + 1e-9 for s in src): return "conflict"
        if len({origin(s["url"]) for s in src}) < 2: worst = "one_source"
    return worst


def is_day(x):
    try: return datetime.date(2026, 1, 1) <= datetime.date.fromisoformat(str(x)) <= datetime.date.today()
    except ValueError: return False


def problems(r, stem):
    e = [f"missing key {k}" for k in KEYS if k not in r]
    if e: return e
    if r["id"] != stem: e.append("id is not the file name")
    if r["category"] not in CATS: e.append(f"category {r['category']}")
    lc = r["link_checked"] or {}; web = lambda u: str(u).startswith(("http://", "https://")); num = lambda x: isinstance(x, (int, float)) and not isinstance(x, bool)
    if not r.get("no_buy_reason"):        # owned by the user, or honestly not sourced yet
        if not web(r["link"]): e.append("no http link")
        if not is_day(lc.get("date")): e.append(f"link date {lc.get('date')}")
        if lc.get("how") not in ("fetched", "search_snippet"): e.append(f"link how {lc.get('how')}")
        if not num(r["price_usd"]) or r["price_usd"] < 0: e.append("no price")
        if r["price_usd"] == 0 and not r.get("included_with"): e.append("price 0 without included_with")
    if not all(web(u) for u in r["alt_links"]): e.append("alt link is not http")
    p = r["pack"]
    if p and not (p.get("qty", 0) > 0 and num(p.get("price_usd"))): e.append("pack")
    if r["mass_g"] is not None and r["mass_basis"] not in ("read", "calculated", "estimate"): e.append("mass without a basis")
    for f in r["fit_critical"]:
        if not num(r["dims_mm"].get(f)): e.append(f"fit-critical {f} has no size")
        elif not r["sources"].get(f): e.append(f"fit-critical {f} has no source")
    for f, v in r["dims_mm"].items():
        if v is not None and not r["sources"].get(f) and f not in r["assumed"]: e.append(f"{f} has no source and is not listed in assumed")
    for f, ss in r["sources"].items():
        for s in ss:
            if not web(s.get("url")) or not is_day(s.get("seen")) or not s.get("kind") or s.get("value") is None: e.append(f"source of {f} incomplete")
            elif f in r["fit_critical"] and not num(s["value"]): e.append(f"source of {f} is not a number")
    if not e and r["trust"] != trust(r): e.append(f"trust says {r['trust']}, sources say {trust(r)}")
    if r["category"] == "servo" and not {"stall_nm", "speed_s_per_60", "travel_deg", "spline"} <= set(r.get("servo") or {}): e.append("servo data")
    if r["id"].startswith(("buck", "bec", "battery")) and not (r["electrical"] or {}).get("i_max_a"): e.append("supply without i_max_a (forge/power.py needs it)")
    return e


def check(folder, need=()):
    bad = {}; recs = {}
    for f in sorted(folder.glob("*.yaml")):
        try: r = recs[f.stem] = yaml.safe_load(f.read_text()); p = problems(r, f.stem)
        except Exception as x: p = [f"unreadable: {type(x).__name__} {x}"]
        if p: bad[f.stem] = p
    for n in need:
        if n not in recs: bad[n] = ["record missing"]
    return bad, recs


def main():
    bad, recs = check(ROOT / "parts", NEED)
    # the check must be able to fail: break a good record in known ways, each must be caught
    good = recs["oled_096_ssd1306"]; faults = {
        "claims agreement": lambda r: r.update(trust="two_sources_agree"), "no price": lambda r: r.update(price_usd=None),
        "bad link": lambda r: r.update(link="amazon"), "future date": lambda r: r["link_checked"].update(date="2099-01-01"),
        "unsourced size": lambda r: r["dims_mm"].update(extra=9.0), "key gone": lambda r: r.pop("sources")}
    missed = []
    with tempfile.TemporaryDirectory() as t:
        for n, hurt in faults.items():
            r = copy.deepcopy(good); hurt(r); f = pathlib.Path(t) / "oled_096_ssd1306.yaml"; f.write_text(yaml.safe_dump(r))
            if not check(pathlib.Path(t))[0]: missed.append(n)
    for k, v in bad.items(): print("BAD", k, "; ".join(v))
    for n in missed: print("CHECK IS BLIND TO:", n)
    for w in ("conflict", "one_source", "two_sources_agree"): print(f"{w}: " + ", ".join(k for k, r in recs.items() if r.get("trust") == w))
    print("no shop: " + (", ".join(k for k, r in recs.items() if r.get("no_buy_reason")) or "none"))
    print(f"{len(recs)} records, {len(bad)} bad, {len(faults) - len(missed)}/{len(faults)} planted faults caught")
    return bool(bad or missed)


if __name__ == "__main__": sys.exit(main())
