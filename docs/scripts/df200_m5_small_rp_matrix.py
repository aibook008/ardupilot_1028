#!/usr/bin/env python3
"""Generate a local M5-out trim: fixed collective ratios, inner-only R/P.

Static zero-inflow experiment, rho=1.16 kg/m3, 350 kg. No yaw constraint.
Motor thrust-coordinate conversion assumes EXPO=.3, SPIN=.15/.95 and
voltage compensation disabled. This is not a constrained runtime allocator.
"""
import csv
import json
import re
from pathlib import Path

import numpy as np
from scipy.optimize import minimize

ROOT = Path(__file__).resolve().parents[2]
RHO = 1.16
EXPO = .3
SPIN_MIN, SPIN_MAX = .15, .95


def main():
    raw = (ROOT / "Tools/autotest/models/df200.json").read_text()
    model = json.loads(re.sub(r"#.*", "", raw))
    mass = model["mass"] * 1.5
    pos = np.array([model[f"motor{i}_position"] for i in range(1, 9)])
    with (ROOT / "docs/df200_inner_bench/135M10_max_rpm.csv").open() as f:
        inner = list(csv.DictReader(f))
    rpm = np.array([float(r["rpm"]) for r in inner])
    thrust = np.array([float(r["thrust_N"]) for r in inner])
    text = (ROOT / "libraries/SITL/SIM_DF200_OuterBench.h").read_text()
    outer = np.array([[float(v) for v in r] for r in re.findall(
        r"\{([\d.]+)f, ([\d.]+)f, ([\d.]+)f, ([\d.]+)f\}", text)])
    alive = [0, 1, 2, 3, 5, 6, 7]
    xy = np.array([-pos[alive, 1], pos[alive, 0]])
    cap = np.r_[np.repeat(thrust[-1], 4), np.repeat(outer[-1, 2], 3)] * RHO / 1.225
    # Keep all seven healthy motors above 5% thrust, then minimise the
    # largest fraction of per-motor thrust capacity (shared reserve).
    target = mass * 9.80665
    result = minimize(lambda z: z[-1], np.r_[cap * target / cap.sum(), .95],
                      bounds=[(.05*c, c) for c in cap] + [(0, 1)],
                      constraints=[
                          {"type": "eq", "fun": lambda z: (np.r_[z[:7].sum(), xy @ z[:7]]
                                                            - [target, 0, 0]) / 1000},
                          {"type": "ineq", "fun": lambda z: z[-1] - z[:7]/cap}],
                      method="SLSQP", options={"maxiter": 1000, "ftol": 1e-11})
    if not result.success:
        raise RuntimeError(result.message)
    trim = result.x[:7]
    std_t = trim * 1.225 / RHO
    inner_rpm = np.interp(std_t[:4], thrust, rpm)
    low = std_t[:4] < thrust[0]
    inner_rpm[low] = rpm[0] * np.sqrt(std_t[:4][low] / thrust[0])
    actuator = np.r_[inner_rpm/rpm[-1],
                     (np.interp(std_t[4:], outer[:, 2], outer[:, 0])-SPIN_MIN)
                     / (SPIN_MAX-SPIN_MIN)]
    u = (1-EXPO)*actuator + EXPO*actuator**2
    q_ref = u.max()

    def forces(v):
        a = (-(1-EXPO) + np.sqrt((1-EXPO)**2+4*EXPO*np.clip(v, 0, 1))) / (2*EXPO)
        r = a[:4] * rpm[-1]
        t = np.interp(r, rpm, thrust)
        below = r < rpm[0]
        t[below] = thrust[0] * (r[below]/rpm[0])**2
        return np.r_[t, np.interp(SPIN_MIN+(SPIN_MAX-SPIN_MIN)*a[4:], outer[:, 0], outer[:, 2])] * RHO/1.225

    def wrench(v):
        t = forces(v)
        return np.r_[t.sum(), xy @ t]

    # Current SIM_Motor.cpp uses inner MAX torque vs RPM, but outer shaft
    # torque still comes from the legacy RPM torque table.
    header = (ROOT / "libraries/SITL/SIM_MotorTable.h").read_text()
    def old_array(name):
        block = re.search(name + r"\[24\] = \{(.*?)\};", header, re.S)[1]
        return np.array([float(v) for v in block.replace("f", "").split(",") if v.strip()])
    outer_rpm = old_array("prop60_rpm")
    outer_q = old_array("prop60_torque_Nm")
    inner_q = np.array([float(r["torque_Nm"]) for r in inner])
    yaw_sign = np.sign([model[f"motor{i+1}_yaw"] for i in alive])

    def yaw_torque(v):
        a = (-(1-EXPO) + np.sqrt((1-EXPO)**2+4*EXPO*np.clip(v, 0, 1))) / (2*EXPO)
        r = a[:4]*rpm[-1]
        q = np.interp(r, rpm, inner_q)
        below = r < rpm[0]
        q[below] = inner_q[0]*(r[below]/rpm[0])**2
        r_outer = np.interp(SPIN_MIN+(SPIN_MAX-SPIN_MIN)*a[4:], outer[:, 0], outer[:, 1])
        oq = np.interp(r_outer, outer_rpm, outer_q)
        below = r_outer < outer_rpm[0]
        oq[below] = outer_q[0]*(r_outer[below]/outer_rpm[0])**2
        return np.dot(yaw_sign, np.r_[q, oq])

    delta = 1e-5
    jac = np.column_stack([(wrench(u+np.eye(7)[i]*delta)-wrench(u-np.eye(7)[i]*delta))
                           / (2*delta) for i in range(7)])
    # Only inner motors respond to R/P. Enforce zero collective and zero
    # cross-axis first-order disturbance at the calibrated trim point.
    gains = np.zeros((7, 2))
    gains[:4] = np.linalg.pinv(jac[:, :4])[:, 1:]
    gains *= .5 / np.max(np.abs(gains), axis=0)
    # Project yaw effectiveness into the null space of lift/roll/pitch.
    # Lua adds bounded rate damping along this direction, independent of the
    # existing heading controller's (potentially saturated) yaw output.
    yaw_jac = np.array([(yaw_torque(u+np.eye(7)[i]*delta)-yaw_torque(u-np.eye(7)[i]*delta))
                        / (2*delta) for i in range(7)])
    direction = (np.eye(7)-np.linalg.pinv(jac) @ jac) @ yaw_jac
    direction /= np.max(np.abs(direction))
    np.testing.assert_allclose(jac @ direction, 0, atol=1e-6)
    assert yaw_jac @ direction > 0
    yaw_vector = np.zeros(8)
    yaw_vector[alive] = np.round(direction, 8)
    # Descent profile: spend part of the available allocation freedom on
    # reducing the static yaw bias, without demanding zero yaw torque.
    yaw_target = -80.0  # Nm, trial design value; not a validated safe yaw rate
    descent = minimize(lambda z: z[-1], np.r_[u, .95],
        bounds=[(.02, .97)]*7 + [(0, .97)],
        constraints=[
            {"type": "eq", "fun": lambda z: np.r_[
                (wrench(z[:7])-[target, 0, 0])/1000,
                (yaw_torque(z[:7])-yaw_target)/50]},
            {"type": "ineq", "fun": lambda z: z[-1]-z[:7]}],
        method="SLSQP", options={"ftol": 1e-10, "maxiter": 1000})
    if not descent.success:
        raise RuntimeError(descent.message)
    u6 = descent.x[:7]
    jac6 = np.column_stack([(wrench(u6+np.eye(7)[i]*delta)-wrench(u6-np.eye(7)[i]*delta))
                            / (2*delta) for i in range(7)])
    yg6 = np.array([(yaw_torque(u6+np.eye(7)[i]*delta)-yaw_torque(u6-np.eye(7)[i]*delta))
                   / (2*delta) for i in range(7)])
    g6 = np.zeros((7, 2))
    g6[:4] = np.linalg.pinv(jac6[:, :4])[:, 1:]
    g6 *= .5/np.max(np.abs(g6), axis=0)
    dir6 = (np.eye(7)-np.linalg.pinv(jac6)@jac6)@yg6
    dir6 /= np.max(np.abs(dir6))
    yaw_vector[alive] = np.round(dir6, 8)
    table6 = np.zeros((8, 5))
    table6[:, 3] = np.arange(1, 9)
    table6[alive, :2] = g6
    table6[alive, 4] = u6/u6.max()
    table6 = np.round(table6, 8)
    np.testing.assert_allclose(wrench(u6), [target, 0, 0], atol=.001)
    np.testing.assert_allclose(jac6 @ yaw_vector[alive], 0, atol=.001)
    assert yg6 @ yaw_vector[alive] > 0
    table = np.zeros((8, 5))
    table[:, 3] = np.arange(1, 9)
    table[alive, :2] = gains
    table[alive, 4] = u / q_ref
    rounded = np.round(table, 8)
    np.testing.assert_allclose(wrench(u), [target, 0, 0], atol=1e-5)
    response = jac @ rounded[alive, :2]
    assert abs(response[0]).max() < .01
    assert abs(response[1, 1]) < .01 and abs(response[2, 0]) < .01
    assert response[1, 0] > 0 and response[2, 1] > 0
    lua = "-- BEGIN GENERATED M5_SMALL_RP\n"
    lua += "-- Static trim: 350 kg, rho=1.16, EXPO=.3, spin=.15/.95, no voltage compensation.\n"
    lua += f"-- Collective reference {q_ref:.6f}; no yaw control; local linearisation only.\n"
    lua += "local M5_SMALL_RP = {\n    -- roll, pitch, yaw, order, throttle\n"
    for i, row in enumerate(rounded):
        lua += "    {" + ", ".join(f"{v:.8f}" for v in row) + f"}}, -- M{i+1}\n"
    lua += "}\n"
    lua += f"-- Descent trial: reduced static yaw bias {yaw_target:.0f} Nm, reference {u6.max():.6f}.\n"
    lua += "local M5_DESCENT = {\n    -- roll, pitch, yaw, order, throttle\n"
    for i, row in enumerate(table6):
        lua += "    {" + ", ".join(f"{v:.8f}" for v in row) + f"}}, -- M{i+1}\n"
    lua += "}\n"
    lua += "-- Positive amplitude produces positive yaw torque; local lift/R/P null space.\n"
    lua += "local M5_YAW_DAMP = {" + ", ".join(f"{v:.8f}" for v in yaw_vector) + "}\n"
    lua += "-- END GENERATED M5_SMALL_RP"
    script = ROOT / "scripts/df200_motor_matrix.lua"
    text = script.read_text()
    if "-- BEGIN GENERATED M5_SMALL_RP" in text:
        text = re.sub(r"-- BEGIN GENERATED M5_SMALL_RP.*?-- END GENERATED M5_SMALL_RP",
                      lambda _: lua, text, flags=re.S)
    else:
        text = text.replace("local AS_LO =", lua + "\n\nlocal AS_LO =", 1)
    script.write_text(text)
    output = ROOT / "docs/motor_failure/figures/m5_small_rp_design.json"
    output.write_text(json.dumps(dict(mass_kg=mass, density_kg_m3=RHO,
        trim_thrust_N=dict(zip([f"M{i+1}" for i in alive], trim.tolist())),
        max_capacity_fraction=float(result.x[-1]), collective_reference=float(q_ref),
        coefficients=rounded.tolist(), linear_response=response.tolist(),
        yaw_damping_direction=yaw_vector.tolist(),
        yaw_damping_Nm_per_unit=float(yg6 @ dir6),
        trim_yaw_torque_Nm=float(yaw_torque(u)),
        yaw_damping_linear_cross_effect=(jac6 @ yaw_vector[alive]).tolist(),
        descent=dict(coefficients=table6.tolist(), collective_reference=float(u6.max()),
                     trim_yaw_torque_Nm=float(yaw_torque(u6)),
                     trim_thrust_N=forces(u6).tolist(),
                     linear_response=(jac6 @ table6[alive, :2]).tolist()),
        validation="static local trim only; no flight validation"), indent=2) + "\n")
    print(lua)
    print("Trim thrust N:", np.round(trim, 3), "max fraction:", result.x[-1])


if __name__ == "__main__":
    main()
