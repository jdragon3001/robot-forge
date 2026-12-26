"""Machine -> MuJoCo model. Mass and inertia come from the CAD solids, so shape and weight cannot disagree."""
from __future__ import annotations
import json, sys
from pathlib import Path
import numpy as np, trimesh
from .assembly import Machine, load, ROOT
from .servo import ServoParams

MM = 1e-3
F = lambda v: " ".join(f"{x:.6g}" for x in np.ravel(v))


def link_inertia(m: Machine, link):
    """(mass kg, com m, 3x3 inertia about com) for everything riding on a link, uniform density per item."""
    parts = []
    for i in m.items:
        if i.link != link: continue
        kg = m.mass(i) / 1000
        if kg <= 0: continue
        p = m.mesh(i).mass_properties
        parts.append((kg, np.asarray(p.center_mass) * MM, p.inertia * (kg / abs(p.volume)) * MM**2))
    M = sum(p[0] for p in parts); C = sum(p[0] * p[1] for p in parts) / M
    if link == m.root and m.meta.get("wire_mass_g"):
        kg = m.meta["wire_mass_g"] / 1000; parts.append((kg, C, np.eye(3) * kg * 0.02**2)); M += kg
    I = np.zeros((3, 3))
    for kg, c, Ic in parts:
        d = c - C; I += Ic + kg * (d @ d * np.eye(3) - np.outer(d, d))
    return M, C, I


def few_corners(h, n=48):
    """Hull of the corners that stick out furthest in n even directions: true outer points, never bigger than the part."""
    k = np.arange(n) + .5; z = 1 - 2 * k / n; a = np.pi * (1 + 5 ** .5) * k; r = np.sqrt(1 - z * z)
    D = np.vstack([np.c_[r * np.cos(a), r * np.sin(a), z], np.eye(3), -np.eye(3)])
    return trimesh.Trimesh(h.vertices[np.unique((h.vertices @ D.T).argmax(0))]).convex_hull


def build(m: Machine, servo=None, floor=True, timestep=0.002, extra_world="", extra_body=None):
    """Returns (xml, meta). Joint zero = design pose. Actuators are plain motors: the servo model makes the torque."""
    ja = " ".join(f'{k}="{v:.6g}"' for k, v in (servo or ServoParams()).mjcf_joint_attrs().items())
    kids = {l: [j for j in m.joints if j.parent == l] for l in m.links}
    assets, masses, skip = [], {}, set(m.meta.get("no_collide", ()))

    def body(link, origin, parent_origin, joint, ind):
        M, C, I = link_inertia(m, link); masses[link] = M; o = np.asarray(origin, float) * MM
        s = f'{ind}<body name="{link}" pos="{F(o - parent_origin)}">\n'
        if joint is None:
            if not m.meta.get("fixed_base"): s += f'{ind}  <freejoint name="root"/>\n'
            s += f'{ind}  <site name="imu" pos="{F(np.asarray(m.meta.get("imu_pos", origin)) * MM - o)}"/>\n'
        else:
            ax = np.asarray(joint.axis, float); ax /= np.linalg.norm(ax)
            s += f'{ind}  <joint name="{joint.name}" type="hinge" axis="{F(ax)}" range="{joint.lo:.5f} {joint.hi:.5f}" limited="true" {ja if joint.servo else ""}/>\n'
        s += (f'{ind}  <inertial pos="{F(C - o)}" mass="{M:.6g}" fullinertia="'
              f'{F([I[0,0], I[1,1], I[2,2], I[0,1], I[0,2], I[1,2]])}"/>\n')
        for i in m.items:
            if i.link != link or i.kind == "screw" or i.name in skip: continue
            mesh = m.mesh(i)
            if max(mesh.extents) < 8: continue
            h = mesh.convex_hull
            if len(h.vertices) > 32: h = few_corners(h)
            assets.append(f'    <mesh name="h_{i.name}" vertex="{F((h.vertices * MM - o).round(6))}"/>')
            s += f'{ind}  <geom name="h_{i.name}" type="mesh" mesh="h_{i.name}" class="hull"/>\n'
        for n, ft in enumerate(m.feet):
            if ft.link == link:
                s += f'{ind}  <geom name="foot{n}" type="sphere" size="{ft.r * MM:.5g}" pos="{F(np.asarray(ft.pos) * MM - o)}" class="foot"/>\n'
        for j in kids[link]: s += body(j.child, j.origin, o, j, ind + "  ")
        return s + (extra_body or {}).get(link, "") + f"{ind}</body>\n"

    tree = body(m.root, m.meta.get("root_origin", (0, 0, 0)), np.zeros(3), None, "    ")
    mu = m.meta.get("foot_mu", 0.8); act = [j for j in m.joints if j.servo]
    ground = f'<geom name="floor" type="plane" size="20 20 0.1" contype="4" conaffinity="2" condim="4" friction="{mu} 0.008 0.0001"/>' if floor else ""
    motors = "\n".join(f'    <motor name="m_{j.name}" joint="{j.name}" gear="1"/>' for j in act)
    xml = f'''<mujoco model="{m.name}">
  <compiler angle="radian" autolimits="true"/>
  <option timestep="{timestep}" integrator="implicitfast" cone="elliptic" impratio="10"/>
  <default>
    <default class="hull"><geom contype="2" conaffinity="4" group="3" friction="0.4 0.005 0.0001"/></default>
    <default class="foot"><geom contype="2" conaffinity="4" condim="4" friction="{mu} 0.008 0.0001" solref="0.008 1" solimp="0.9 0.98 0.0015" group="2"/></default>
  </default>
  <asset>
{chr(10).join(assets)}
  </asset>
  <worldbody>
    {ground}
{extra_world}{tree}  </worldbody>
  <actuator>
{motors}
  </actuator>
  <sensor>
    <gyro name="gyro" site="imu"/><accelerometer name="acc" site="imu"/><framequat name="quat" objtype="site" objname="imu"/>
  </sensor>
</mujoco>
'''
    meta = dict(name=m.name, joints=[j.name for j in m.joints], actuated=[j.name for j in act],
                lo=[j.lo for j in m.joints], hi=[j.hi for j in m.joints], stand=[m.stand.get(j.name, 0.0) for j in m.joints],
                feet=[f"foot{i}" for i in range(len(m.feet))], mass_kg=sum(masses.values()), link_mass=masses,
                root_height=stand_height(m), gait=m.gait, supply=m.supply, **({"ik": m.meta["ik"]} if "ik" in m.meta else {}))
    return xml, meta


def stand_height(m: Machine):
    """Root body z (m) so that the lowest foot just touches the floor in the standing pose."""
    o = m.meta.get("root_origin", (0, 0, 0))[2]
    if not m.feet: return o * MM
    T = m.fk(m.stand); lo = min((T[f.link] @ np.r_[f.pos, 1])[2] - f.r for f in m.feet)
    return (o - lo) * MM


def write(m: Machine, out=None):
    out = Path(out or ROOT / "machines" / m.name / "build"); out.mkdir(parents=True, exist_ok=True)
    xml, meta = build(m); (out / "robot.xml").write_text(xml); (out / "robot.json").write_text(json.dumps(meta, indent=1))
    return out / "robot.xml", meta


if __name__ == "__main__":
    p, meta = write(load(sys.argv[1])); print(p, f'{meta["mass_kg"]*1000:.1f} g')
