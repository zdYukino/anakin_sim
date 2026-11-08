#!/usr/bin/env python3
"""Offline G1 sensor-mount check; no simulator process, DDS or hardware is started."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

import mujoco
import numpy as np


def check(condition, reason):
    if not condition:
        raise AssertionError(reason)


def tree_without_secondary_site(element):
    return (element.tag, sorted(element.attrib.items()), [
        tree_without_secondary_site(child) for child in element
        if not (child.tag == "site" and child.get("name") == "secondary_imu")])


def rotation(axis, angle):
    c, s = np.cos(angle), np.sin(angle)
    if axis == "x":
        return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])
    if axis == "y":
        return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def sensor(model, data, name):
    index = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SENSOR, name)
    check(index >= 0, f"Missing sensor {name}")
    address, dimension = model.sensor_adr[index], model.sensor_dim[index]
    return data.sensordata[address:address + dimension].copy()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--baseline", default="HEAD", help="Git revision before the site correction")
    parser.add_argument("--output", type=Path, help="Optional JSON evidence path")
    args = parser.parse_args()
    if args.output:
        args.output = args.output.resolve()
    repo = Path(__file__).resolve().parents[1]
    relative = "unitree_robots/g1/g1_29dof.xml"
    current = (repo / relative).read_text()
    baseline = subprocess.check_output(["git", "show", f"{args.baseline}:{relative}"], cwd=repo, text=True)
    check(tree_without_secondary_site(ET.fromstring(baseline)) ==
          tree_without_secondary_site(ET.fromstring(current)),
          "Robot configuration or sensor layout changed beyond secondary site placement")
    os.chdir(repo / "unitree_robots/g1")
    old = mujoco.MjModel.from_xml_string(baseline)
    model = mujoco.MjModel.from_xml_string(current)
    # Physical-model and sensor-layout arrays are independent of site attachment.
    unchanged = ["qpos0", "body_pos", "body_quat", "body_ipos", "body_iquat", "body_mass", "body_inertia",
                 "jnt_pos", "jnt_axis", "jnt_range", "dof_armature", "dof_damping", "dof_frictionloss",
                 "geom_pos", "geom_quat", "geom_size", "geom_friction", "geom_solref", "geom_solimp",
                 "actuator_trnid", "actuator_gear", "actuator_ctrlrange", "actuator_forcerange",
                 "actuator_gainprm", "actuator_biasprm", "sensor_type", "sensor_adr", "sensor_dim"]
    for name in unchanged:
        check(np.array_equal(getattr(old, name), getattr(model, name)), f"Changed model array {name}")
    for index in range(model.nsensor):
        check(mujoco.mj_id2name(old, mujoco.mjtObj.mjOBJ_SENSOR, index) ==
              mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_SENSOR, index), "Sensor order changed")
    check(np.all(model.sensor_dim[:87] == 1) and model.sensor_adr[86] == 86,
          "The first 87 canonical motor sensor scalars changed")
    site = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "secondary_imu")
    check(mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, model.site_bodyid[site]) == "torso_link",
          "Secondary IMU is not attached to the waist-pitch child torso")
    np.testing.assert_array_equal(model.site_pos[site], [-.03959, -.00224, .14792])
    np.testing.assert_array_equal(model.site_quat[site], [1, 0, 0, 0])
    cases = []
    for angles, rates in [([0., 0., 0.], [0., 0., 0.]),
                          ([0., 0., .31], [0., 0., .8]),
                          ([.2, -.1, .25], [.4, -.3, .8])]:
        data, old_data = mujoco.MjData(model), mujoco.MjData(old)
        for angle, rate, name in zip(angles, rates, ["waist_yaw_joint", "waist_roll_joint", "waist_pitch_joint"]):
            joint = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
            data.qpos[model.jnt_qposadr[joint]] = angle
            data.qvel[model.jnt_dofadr[joint]] = rate
        old_data.qpos[:] = data.qpos
        old_data.qvel[:] = data.qvel
        mujoco.mj_forward(model, data)
        mujoco.mj_forward(old, old_data)
        rz, rx, ry = rotation("z", angles[0]), rotation("x", angles[1]), rotation("y", angles[2])
        expected_rotation = rz @ rx @ ry
        expected_world_omega = (rates[0] * np.array([0., 0., 1.]) +
                                rates[1] * rz @ np.array([1., 0., 0.]) +
                                rates[2] * rz @ rx @ np.array([0., 1., 0.]))
        expected_gyro = expected_rotation.T @ expected_world_omega
        expected_quat = np.empty(4)
        mujoco.mju_mat2Quat(expected_quat, expected_rotation.flatten())
        quat = sensor(model, data, "secondary_imu_quat")
        gyro = sensor(model, data, "secondary_imu_gyro")
        np.testing.assert_allclose(quat, expected_quat, atol=1e-12, rtol=0)
        np.testing.assert_allclose(gyro, expected_gyro, atol=1e-12, rtol=0)
        for name in ["imu_quat", "imu_gyro", "imu_acc"]:
            np.testing.assert_allclose(sensor(model, data, name), sensor(old, old_data, name), atol=1e-12, rtol=0)
        np.testing.assert_array_equal(data.sensordata[:87], old_data.sensordata[:87])
        cases.append({"waist_angles_rad": angles, "waist_rates_rad_s": rates,
                      "torso_quaternion_wxyz": quat.tolist(), "torso_gyro_rad_s": gyro.tolist(),
                      "pelvis_gyro_rad_s": sensor(model, data, "imu_gyro").tolist()})
    evidence = {"result": "passed", "scope": "offline model/sensor check; no DDS, closed-loop or hardware claim",
                "mujoco_version": mujoco.__version__, "baseline_revision": subprocess.check_output(
                    ["git", "rev-parse", args.baseline], cwd=repo, text=True).strip(),
                "baseline_xml_sha256": hashlib.sha256(baseline.encode()).hexdigest(),
                "current_xml_sha256": hashlib.sha256(current.encode()).hexdigest(),
                "unchanged_model_arrays": unchanged, "sensor_layout_unchanged": True,
                "secondary_parent": "torso_link", "secondary_position_m": model.site_pos[site].tolist(),
                "secondary_quaternion_wxyz": model.site_quat[site].tolist(), "cases": cases}
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(evidence, indent=2) + "\n")
    print(json.dumps(evidence, indent=2))


if __name__ == "__main__":
    main()
