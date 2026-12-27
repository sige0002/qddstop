"""Replay the bundled brake torques through a second rigid-body engine.

Run with the optional 'audit' dependencies. MuJoCo receives the same input
URDF, inertia assumptions and effort history. No Pinocchio mass matrices
or state estimates are passed to MuJoCo after initialization.
"""

from __future__ import annotations

import json
from pathlib import Path
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np

from qddstop import load_scene

DATA = Path(__file__).resolve().parents[1] / "src" / "qddstop" / "data"


def build(source: dict) -> mj.MjModel:
    root = ET.parse(DATA / source["urdf"]).getroot()
    if any(x != 0 for x in source["locked"].values()):
        raise ValueError("this cross-check assumes locked fingers at zero")
    for joint in root.findall("joint"):
        if "finger_joint" in joint.attrib["name"]:
            joint.set("type", "fixed")
            for el in list(joint):
                if el.tag not in ("origin", "parent", "child"):
                    joint.remove(el)
    for i, mass in enumerate(source["payloads"]):
        link_name = f"test_payload_{i}"
        link = ET.SubElement(root, "link", name=link_name)
        inertial = ET.SubElement(link, "inertial")
        ET.SubElement(inertial, "mass", value=str(mass["mass"]))
        # A tiny positive inertia approximates a point mass.
        ET.SubElement(
            inertial, "inertia", ixx="1e-12", iyy="1e-12", izz="1e-12", ixy="0", iyz="0", ixz="0"
        )
        joint = ET.SubElement(root, "joint", name=link_name + "_mount", type="fixed")
        ET.SubElement(joint, "parent", link=mass["link"])
        ET.SubElement(joint, "child", link=link_name)
        ET.SubElement(joint, "origin", xyz=" ".join(map(str, mass["center"])))
    model = mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    if [model.joint(k).name for k in range(model.nv)] != source["joint_order"]:
        raise ValueError("MuJoCo and scenario joint orders differ")
    model.dof_armature[:] = source["armature"]
    model.dof_damping[:] = source["viscous"]
    model.opt.timestep = source["dt"]
    model.opt.integrator = mj.mjtIntegrator.mjINT_RK4
    # Both calculations study unconstrained fixed-base dynamics.
    model.opt.disableflags = int(mj.mjtDisableBit.mjDSBL_CONSTRAINT)
    return model


def crosscheck() -> dict:
    path = DATA / "openarm.json"
    scene = load_scene(path)
    model = build(json.loads(path.read_text(encoding="utf-8")))
    trace = scene.run()
    if trace.fault or trace.hold_s is None:
        raise ValueError("reference brake failed")
    data = mj.MjData(model)
    data.qpos[:], data.qvel[:] = scene.q, scene.v
    q, v = [scene.q], [scene.v]
    for tau in trace.tau:
        data.qfrc_applied[:] = tau
        mj.mj_step(model, data)
        q.append(data.qpos.copy())
        v.append(data.qvel.copy())
    np.testing.assert_allclose(q, trace.q, atol=1e-6, rtol=0)
    np.testing.assert_allclose(v, trace.v, atol=1e-5, rtol=0)
    return {
        "mujoco": mj.__version__,
        "intervals": len(trace.tau),
        "max_abs_q_rad": float(np.abs(np.asarray(q) - trace.q).max()),
        "max_abs_v_rad_s": float(np.abs(np.asarray(v) - trace.v).max()),
    }


if __name__ == "__main__":
    print(json.dumps(crosscheck(), indent=2))
