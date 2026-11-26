#!/usr/bin/env python3
"""Fit MiniArm static mass/COM parameters from GRAVMC,v1 logs.

This script only reads the sampling log and writes generated artifacts. It
never embeds or copies generated parameters into firmware source files. The
generated C/URDF artifacts are standalone outputs for manual integration. A
Pinocchio-loadable URDF is required when running the physical fit.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import re
import sys
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path

import numpy as np


TOOLS_DIR = Path(__file__).resolve().parent
USERLIB_DIR = TOOLS_DIR.parent
PROJECT_DIR = USERLIB_DIR.parent
DEFAULT_LOG = Path(r"C:\Users\didib\Desktop\20261013vision1_0.log")
DEFAULT_URDF = Path(r"E:\RoboMaster\solidwork\urdf\7Arm_vision2.0URDF5\urdf\7Arm_vision2.0URDF5.urdf")
DEFAULT_MODEL_DIR = Path(r"E:\RoboMaster\mini7")
DEFAULT_REPORT_ROOT = TOOLS_DIR / "gravity_fit"
DEFAULT_C_NAME = "mini7_gravity_model.c"
DEFAULT_URDF_NAME = "mini7_fitted.urdf"
DEFAULT_C_SOURCE = Path(r"D:\RmProgram\EngineeringProject\Phoenix_27_Engineering\MiniArm_Test\UserLib_for_private_ZKN\Robomodule\gravity\gravity_alg_for_sampling_debug\gravity_alg.c")

AXES = ("p0", "p1", "p2", "p3", "p4", "p5")
JOINT_COUNT = 7
CONTROLLED_COUNT = 6
REQUIRED_VALID_MASK = (1 << CONTROLLED_COUNT) - 1
IDENTIFIED_LINK_COUNT = 6
FIT_TAU_AXES = (1, 2, 3, 4, 5)
EXCLUDED_TAU_AXES = (0,)

# GRAVMC,v1 wire layout emitted by master_gravity_sampling.c. Keep these
# offsets explicit so future additions cannot silently shift the parsed data.
GRAVMC_FIELD_COUNT = 40
GRAVMC_TARGET_SLICE = slice(6, 12)
GRAVMC_Q_SLICE = slice(12, 19)
GRAVMC_TAU_SLICE = slice(19, 25)
GRAVMC_CMD_SLICE = slice(25, 31)
GRAVMC_ERR_INDEX = 31
GRAVMC_QDOT_INDEX = 32
GRAVMC_TEMP_SLICE = slice(33, 39)
GRAVMC_VALID_MASK_INDEX = 39

# This is the kinematic layout consumed by c_robotics.c/link_c_t_init.  The
# URDF is used for the physical fit, while the generated C artifact keeps the
# firmware's established DH convention and joint indexing.
C_DH_FORM = (
    (0.0, 0.0, 0.0, math.pi / 2.0),
    (0.0, 0.0, 0.01899, -math.pi / 2.0),
    (0.0, 0.28973, 0.01285, -math.pi / 2.0),
    (0.0, 0.09489, 0.0, math.pi / 2.0),
    (0.0, 0.22856, 0.0, -math.pi / 2.0),
    (0.0, 0.0, 0.0, math.pi / 2.0),
    (0.0, 0.08549, 0.0, 0.0),
)
# Offsets from the current C linkInit/gravity_alg.c model.
C_OFFSETS = (0.0, 0.3018, -math.pi / 2.0, -math.pi / 2.0 + 0.1309, 0.0, 0.0, 0.0)
C_Q_MIN = (-3.0 * math.pi / 2.0, -math.pi / 2.0, -math.pi, -math.pi / 2.0,
           -math.pi, -math.pi / 2.0, -math.pi)
C_Q_MAX = (math.pi / 2.0, math.pi / 2.0, math.pi, math.pi / 2.0,
           math.pi, math.pi / 2.0, math.pi)
C_JOINT_SIGN = (-1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0)
# Active motor-array order. motor_devices.c swaps configs [0] and [1], so
# these are the MIT P gains actually used by sampled axes p0..p5.
MIT_KP_DEFAULT = (15.0, 75.0, 45.0, 45.0, 15.0, 10.0)
C_MASS_PRIOR = (0.55587, 0.40481, 0.312034195216484, 0.25853,
                0.303463630728796, 0.129148851052576)
C_COM_PRIOR = (
    (-0.015583, 0.0035851, 0.059014),
    (8.8284e-06, 0.059732, 0.013162),
    (-4.94067280449872e-05, 0.000618107754894154, -0.0569244083655136),
    (-4.4573e-05, -0.020846, 0.061276),
    (4.47072347273259e-05, 0.0106265333762646, -0.058039093425742),
    (3.65813779051871e-06, -0.0522002856563553, 0.00271538190875549),
)
C_LINK_INERTIA = (
    (0.00084897, -4.8549e-05, 5.183e-05, -4.8549e-05, 0.00092702, -7.7211e-05,
     5.183e-05, -7.7211e-05, 0.00036775),
    (0.00026761, -2.9167e-09, -5.7466e-08, -2.9167e-09, 0.00024352, -6.0417e-05,
     -5.7466e-08, -6.0417e-05, 0.00023025),
    (0.000270817089313983, -6.28738405809649e-07, -1.04762229912249e-06,
     -6.28738405809649e-07, 0.000283116896971494, 2.13562911570549e-05,
     -1.04762229912249e-06, 2.13562911570549e-05, 8.96381450582965e-05),
    (0.00012147, -1.9436e-08, 4.4498e-08, -1.9436e-08, 0.00015802, 2.0932e-05,
     4.4498e-08, 2.0932e-05, 0.00010222),
    (0.000265750920568124, 9.18840643468551e-09, -9.11529256373679e-09,
     9.18840643468551e-09, 0.000277437497911395, 3.15742875158872e-05,
     -9.11529256373679e-09, 3.15742875158872e-05, 8.73234783597573e-05),
    (4.71332064770301e-05, 8.71231680097691e-09, 3.8797320782598e-08,
     8.71231680097691e-09, 6.24376210405902e-05, -3.9431565688434e-06,
     3.8797320782598e-08, -3.9431565688434e-06, 4.34076979852554e-05),
    (0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
)

# Adapted from the reference controller's ridge + Huber workflow. The
# physical regressor remains Pinocchio/C-DH based; these values only control
# the regularization and robust weighting around that regressor.
RIDGE_CANDIDATES = (0.03, 0.1, 0.3, 1.0, 3.0, 10.0)
FOLD_COUNT = 5
HUBER_ITERS = 6
HUBER_DELTA_MULT = 1.5
MIN_ROBUST_WEIGHT = 0.2
MEAN_GRAVITY_CONSTRAINT_GAIN = 1000.0


@dataclass
class Sample:
    seq: int
    pair_id: int
    pass_name: str
    tick_ms: int
    target_rad: np.ndarray
    q_rad: np.ndarray
    tau: np.ndarray
    cmd: np.ndarray
    err_deg: float
    qdot_rad_s: float
    temps: np.ndarray
    valid_mask: int


@dataclass
class PairedSample:
    pair_id: int
    target_rad: np.ndarray
    q_rad: np.ndarray
    tau: np.ndarray
    cmd: np.ndarray
    friction_delta: np.ndarray
    weight: float
    err_deg: float
    qdot_rad_s: float


def checksum_ok(line: str) -> bool:
    if "*" not in line:
        return False
    body, checksum = line.rsplit("*", 1)
    checksum = checksum.strip()
    if len(checksum) != 2:
        return False
    value = 0
    for ch in body:
        value ^= ord(ch)
    try:
        return value == int(checksum[:2], 16)
    except ValueError:
        return False


def parse_sample(line: str) -> Sample | None:
    """Parse the current MiniArm emitter layout.

    Fields after ``GRAVMC,v1`` are:
    seq,pair,pass,tick,target[6],q[7],tau[6],cmd[6],err,qdot,temp[6],mask.
    """
    if not line.startswith("GRAVMC,v1,") or not checksum_ok(line):
        return None
    fields = line.rsplit("*", 1)[0].split(",")
    if len(fields) != GRAVMC_FIELD_COUNT or fields[0:2] != ["GRAVMC", "v1"]:
        return None
    try:
        seq = int(fields[2])
        pair_id = int(fields[3])
        pass_name = fields[4]
        tick_ms = int(fields[5])
        if pass_name not in ("F", "R"):
            return None
        target = np.asarray([float(v) for v in fields[GRAVMC_TARGET_SLICE]], dtype=float)
        q_rad = np.asarray([float(v) for v in fields[GRAVMC_Q_SLICE]], dtype=float)
        tau = np.asarray([float(v) for v in fields[GRAVMC_TAU_SLICE]], dtype=float)
        cmd = np.asarray([float(v) for v in fields[GRAVMC_CMD_SLICE]], dtype=float)
        err_deg = float(fields[GRAVMC_ERR_INDEX])
        qdot = float(fields[GRAVMC_QDOT_INDEX])
        temps = np.asarray([float(v) for v in fields[GRAVMC_TEMP_SLICE]], dtype=float)
        valid_mask = int(fields[GRAVMC_VALID_MASK_INDEX])
    except (ValueError, IndexError):
        return None
    all_values = np.concatenate((target, q_rad, tau, cmd, temps))
    if not np.all(np.isfinite(all_values)) or not math.isfinite(err_deg) or not math.isfinite(qdot):
        return None
    if (valid_mask & REQUIRED_VALID_MASK) != REQUIRED_VALID_MASK:
        return None
    return Sample(seq, pair_id, pass_name, tick_ms, target, q_rad, tau, cmd, err_deg, qdot, temps, valid_mask)


def load_samples(path: Path) -> tuple[list[Sample], dict[str, int]]:
    stats = {"lines": 0, "accepted": 0, "rejected": 0}
    samples: list[Sample] = []
    for raw in path.read_text(encoding="utf-8", errors="ignore").splitlines():
        stats["lines"] += 1
        sample = parse_sample(raw.strip())
        if sample is None:
            if raw.startswith("GRAVMC,"):
                stats["rejected"] += 1
            continue
        stats["accepted"] += 1
        samples.append(sample)
    return samples, stats


def circular_mean(a: float, b: float) -> float:
    return math.atan2(math.sin(a) + math.sin(b), math.cos(a) + math.cos(b))


def pair_samples(samples: list[Sample], allow_single_pass: bool) -> tuple[list[PairedSample], dict[str, int]]:
    grouped: dict[int, dict[str, Sample]] = {}
    for sample in samples:
        grouped.setdefault(sample.pair_id, {})[sample.pass_name] = sample

    paired: list[PairedSample] = []
    stats = {"paired": 0, "single_pass": 0}
    for pair_id in sorted(grouped):
        item = grouped[pair_id]
        if "F" not in item or "R" not in item:
            stats["single_pass"] += 1
            if not allow_single_pass:
                continue
            one = item.get("F", item.get("R"))
            paired.append(PairedSample(pair_id, one.target_rad.copy(),
                                       one.q_rad[:CONTROLLED_COUNT].copy(), one.tau.copy(), one.cmd.copy(),
                                       np.zeros(CONTROLLED_COUNT), 0.5, one.err_deg, one.qdot_rad_s))
            continue
        forward, reverse = item["F"], item["R"]
        q = np.asarray([circular_mean(forward.q_rad[i], reverse.q_rad[i]) for i in range(CONTROLLED_COUNT)])
        target = np.asarray([circular_mean(forward.target_rad[i], reverse.target_rad[i])
                             for i in range(CONTROLLED_COUNT)])
        tau = 0.5 * (forward.tau + reverse.tau)
        cmd = 0.5 * (forward.cmd + reverse.cmd)
        delta = forward.tau - reverse.tau
        friction_score = float(np.mean(np.abs(delta)))
        tracking_score = max(forward.err_deg, reverse.err_deg)
        weight = max(0.1, min(1.0, 1.0 / (1.0 + 0.15 * friction_score + 0.10 * tracking_score)))
        paired.append(PairedSample(pair_id, target, q, tau, cmd, delta, weight, tracking_score,
                                   max(forward.qdot_rad_s, reverse.qdot_rad_s)))
        stats["paired"] += 1
    return paired, stats


def pair_folds(pair_ids: np.ndarray) -> list[tuple[np.ndarray, np.ndarray]]:
    unique = np.unique(pair_ids.astype(int))
    folds = []
    for fold in range(min(FOLD_COUNT, len(unique))):
        test_ids = set(unique[fold::FOLD_COUNT].tolist())
        test_mask = np.asarray([int(pid) in test_ids for pid in pair_ids], dtype=bool)
        if np.any(test_mask) and np.any(~test_mask):
            folds.append((~test_mask, test_mask))
    return folds


def parse_vector(text: str, expected: int, name: str) -> np.ndarray:
    values = np.asarray([float(v.strip()) for v in text.split(",")], dtype=float)
    if values.size != expected:
        raise ValueError(f"{name} requires {expected} comma-separated values")
    return values


def load_c_base_parameters(path: Path) -> tuple[tuple[float, ...], tuple[tuple[float, ...], ...], tuple[tuple[float, ...], ...]]:
    """Read mess/centroid/inertia literals from the current gravity_alg.c."""
    text = path.read_text(encoding="utf-8", errors="ignore")
    mass_match = re.search(r"\.mess\s*=\s*\{(.*?)\}\s*,", text, re.S)
    com_match = re.search(r"\.centroid\s*=\s*\{(.*?)\}\s*,\s*\.inertia", text, re.S)
    inertia_match = re.search(r"\.inertia\s*=\s*\{(.*?)\}\s*,\s*\.gravity", text, re.S)
    if not (mass_match and com_match and inertia_match):
        raise RuntimeError(f"could not parse C gravity parameters from {path}")
    number = r"[-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][-+]?\d+)?"
    parse_numbers = lambda block: [float(v) for v in re.findall(number, block)]
    masses = tuple(parse_numbers(mass_match.group(1))[:JOINT_COUNT])
    com_values = parse_numbers(com_match.group(1))
    inertia_values = parse_numbers(inertia_match.group(1))
    if len(masses) != JOINT_COUNT or len(com_values) != JOINT_COUNT * 3 or len(inertia_values) != JOINT_COUNT * 9:
        raise RuntimeError(f"unexpected C gravity parameter dimensions in {path}")
    com = tuple(tuple(com_values[i * 3:i * 3 + 3]) for i in range(JOINT_COUNT))
    inertia = tuple(tuple(inertia_values[i * 9:i * 9 + 9]) for i in range(JOINT_COUNT))
    return masses, com, inertia


def load_c_control_parameters(path: Path) -> tuple[tuple[float, ...], tuple[float, ...]]:
    """Read the active gravity scale and bias from gravity_alg.c."""
    text = path.read_text(encoding="utf-8", errors="ignore")
    # Do not parse stale values left in C comments.
    text = re.sub(r"/\*.*?\*/|//[^\r\n]*", "", text, flags=re.S)
    number = r"[-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][-+]?\d+)?"
    kg_match = re.search(r"\.kg_hold\s*=\s*\{(.*?)\}", text, re.S)
    bias_match = re.search(r"\.bias\s*=\s*\{(.*?)\}", text, re.S)
    if not (kg_match and bias_match):
        raise RuntimeError(f"could not parse kg_hold/bias from {path}")
    kg_hold = tuple(float(v) for v in re.findall(number, kg_match.group(1)))
    bias = tuple(float(v) for v in re.findall(number, bias_match.group(1)))
    if len(kg_hold) != JOINT_COUNT or len(bias) != JOINT_COUNT:
        raise RuntimeError(f"unexpected kg_hold/bias dimensions in {path}")
    return kg_hold, bias


def load_urdf_base_parameters(path: Path) -> tuple[tuple[float, ...], tuple[tuple[float, ...], ...], tuple[tuple[float, ...], ...]]:
    """Read Link1..Link6 inertial values from the selected URDF."""
    root = ET.parse(path).getroot()
    masses = []
    coms = []
    inertias = []
    for index in range(1, IDENTIFIED_LINK_COUNT + 1):
        link = root.find(f"./link[@name='Link{index}']")
        inertial = link.find("inertial") if link is not None else None
        if inertial is None:
            raise RuntimeError(f"URDF missing inertial data for Link{index}")
        origin = inertial.find("origin")
        mass_node = inertial.find("mass")
        inertia_node = inertial.find("inertia")
        if origin is None or mass_node is None or inertia_node is None:
            raise RuntimeError(f"URDF incomplete inertial data for Link{index}")
        coms.append(tuple(float(v) for v in origin.attrib["xyz"].split()))
        masses.append(float(mass_node.attrib["value"]))
        inertias.append(tuple(float(inertia_node.attrib[k]) for k in ("ixx", "ixy", "ixz", "ixy", "iyy", "iyz", "ixz", "iyz", "izz")))
    masses.extend([0.0])
    coms.extend([(0.0, 0.0, 0.0)])
    inertias.extend([(0.0,) * 9])
    return tuple(masses), tuple(coms), tuple(inertias)


def fit_with_pinocchio(paired: list[PairedSample], urdf: Path, gravity: np.ndarray,
                       tau_scale: np.ndarray, tau_sign: np.ndarray,
                       fit_torque_source: str,
                       mit_kp: np.ndarray,
                       kg_hold: np.ndarray, base_bias: np.ndarray,
                       com_bound: float, bias_bound: float,
                       base_masses: tuple[float, ...],
                       base_coms: tuple[tuple[float, ...], ...],
                       base_inertias: tuple[tuple[float, ...], ...],
                       base_source: str) -> dict:
    try:
        import pinocchio as pin  # type: ignore
    except ImportError as exc:
        raise RuntimeError("pinocchio is required to run the physical fit") from exc

    ET.parse(urdf)

    def make_dh_model(target_link: int | None = None,
                      mass: float = 0.0,
                      lever: np.ndarray | None = None):
        """Build the exact SDH chain consumed by c_robotics.c."""
        model = pin.Model()
        model.gravity.linear = np.array(gravity, dtype=float, copy=True)
        parent_id = 0
        link_frames = []
        previous_post = pin.SE3.Identity()
        for index, (theta, d, a, alpha) in enumerate(C_DH_FORM):
            # Standard DH: RotZ(q+offset) Tz(d) Tx(a) Rx(alpha).
            # Tz commutes with RotZ, so it is the revolute joint placement;
            # Tx(a)Rx(alpha) places the link frame after the joint rotation.
            joint_placement = previous_post * pin.SE3(
                np.eye(3), np.array([0.0, 0.0, d])
            )
            joint_id = model.addJoint(
                parent_id, pin.JointModelRZ(), joint_placement, f"Link{index + 1}"
            )
            post_rotation = pin.utils.rotate("x", alpha)
            post_placement = pin.SE3(post_rotation, np.array([a, 0.0, 0.0]))
            link_frames.append((joint_id, post_placement))
            body_mass = float(mass) if index == target_link else 0.0
            body_com = (np.array(lever, dtype=float, copy=True) if index == target_link
                        and lever is not None else np.zeros(3, dtype=float))
            body_inertia = pin.Inertia(
                body_mass, body_com, np.zeros((3, 3), dtype=float)
            )
            model.appendBodyToJoint(joint_id, body_inertia, post_placement)
            parent_id = joint_id
            previous_post = post_placement
        return model, link_frames

    model, link_frames = make_dh_model()
    joint_ids = [joint_id for joint_id, _ in link_frames[:IDENTIFIED_LINK_COUNT]]
    link_names = [f"Link{i + 1}" for i in range(IDENTIFIED_LINK_COUNT)]
    base = {jid: (float(base_masses[i]), np.asarray(base_coms[i], dtype=float),
                  np.asarray(base_inertias[i], dtype=float).reshape(3, 3))
            for i, jid in enumerate(joint_ids)}

    q_rows = []
    tau_rows = []
    weights = []
    for sample in paired:
        q = pin.neutral(model)
        for axis, jid in enumerate(joint_ids):
            q[model.idx_qs[jid]] = C_JOINT_SIGN[axis] * float(sample.q_rad[axis]) + C_OFFSETS[axis]
        # The seventh axis has no measured torque and carries no payload.
        q[model.idx_qs[link_frames[6][0]]] = C_OFFSETS[6]
        q_rows.append(q)
        # Feedback torque includes the motor's internal MIT position loop.
        # Remove the estimated P contribution before fitting the physical
        # feedforward model. The log only contains max joint speed, not each
        # axis velocity, so the internal D contribution is intentionally not
        # subtracted here and remains part of the residual uncertainty.
        if fit_torque_source == "command":
            mapped_tau = sample.cmd.copy()
        elif fit_torque_source == "correction":
            # At static equilibrium the MIT loop reports the total output torque
            # tau = t_ff + kp*(p_des - p) + kd*(0 - qdot), with t_ff being the
            # logged command. The additive feedforward correction the model
            # still needs is exactly the shortfall tau - t_ff, i.e. the torque
            # the position loop is currently supplying on top of the command.
            # Do NOT subtract the kp*(p_des - p) term here: that term IS the
            # shortfall we must recover. Subtracting it leaves only the near
            # zero static kd/noise term, which would drive the fitted correction
            # to ~0 and leave the new feedforward almost identical to the old.
            mapped_tau = sample.tau.copy() - sample.cmd
        else:
            mapped_tau = sample.tau.copy()
        mapped_tau[0] *= C_JOINT_SIGN[0]
        tau_rows.append(mapped_tau * tau_sign * tau_scale)
        weights.append(sample.weight)
    q_rows = np.asarray(q_rows)
    tau_rows = np.asarray(tau_rows)
    weights = np.asarray(weights)
    # Gravity is linear in each link mass and first moment (mass * COM).
    # Evaluate Pinocchio basis responses once, then solve a weighted linear
    # system. This avoids both Pinocchio Eigen-storage mutation and the
    # Windows LAPACK/SVD crash observed in scipy.optimize.least_squares.
    def gravity_response(target_jid: int, mass: float, lever: np.ndarray) -> np.ndarray:
        target_link = joint_ids.index(target_jid)
        basis_model, _ = make_dh_model(target_link, mass, lever)
        basis_data = pin.Data(basis_model)
        return np.asarray([
            np.asarray(pin.computeGeneralizedGravity(basis_model, basis_data, q), dtype=float)[:CONTROLLED_COUNT]
            for q in q_rows
        ])

    basis_mass: dict[int, np.ndarray] = {}
    basis_first_moment: dict[int, list[np.ndarray]] = {}
    for jid in joint_ids:
        zero = gravity_response(jid, 1.0, np.zeros(3, dtype=float))
        basis_mass[jid] = zero
        basis_first_moment[jid] = []
        for axis in range(3):
            lever = np.zeros(3, dtype=float)
            lever[axis] = 1.0
            basis_first_moment[jid].append(gravity_response(jid, 1.0, lever) - zero)

    fit_axis_count = len(FIT_TAU_AXES)
    physical_parameter_count = len(joint_ids) * 4
    parameter_count = physical_parameter_count + fit_axis_count
    sample_count = len(paired)
    design = np.zeros((sample_count, fit_axis_count, parameter_count), dtype=float)
    target_rows = tau_rows[:, FIT_TAU_AXES].copy()
    if fit_torque_source == "correction":
        # Fit increments around the current C model. Gravity-model increments
        # are scaled by the active per-axis kg_hold; bias increments are already
        # in commanded motor torque units.
        axis_scales = np.asarray(kg_hold, dtype=float) * tau_sign * tau_scale
        target_rows = target_rows
    else:
        axis_scales = tau_sign * tau_scale
    for sample_index in range(sample_count):
        row = sample_index * CONTROLLED_COUNT
        for link_index, jid in enumerate(joint_ids):
            col = link_index * 4
            design[sample_index, :, col] = (basis_mass[jid][sample_index, FIT_TAU_AXES] *
                                               axis_scales[list(FIT_TAU_AXES)])
            for axis in range(3):
                design[sample_index, :, col + 1 + axis] = (
                    basis_first_moment[jid][axis][sample_index, FIT_TAU_AXES] *
                    axis_scales[list(FIT_TAU_AXES)])
        design[sample_index, :, len(joint_ids) * 4:] = np.eye(fit_axis_count)

    prior = np.zeros(parameter_count, dtype=float)
    prior_sigma = np.zeros(parameter_count, dtype=float)
    for link_index in range(IDENTIFIED_LINK_COUNT):
        col = link_index * 4
        mass = float(base_masses[link_index])
        com = np.asarray(base_coms[link_index], dtype=float)
        prior[col] = 0.0 if fit_torque_source == "correction" else mass
        prior_sigma[col] = 0.25
        for axis in range(3):
            prior[col + 1 + axis] = 0.0 if fit_torque_source == "correction" else mass * com[axis]
            prior_sigma[col + 1 + axis] = 0.04
    prior[len(joint_ids) * 4:] = 0.0
    prior_sigma[len(joint_ids) * 4:] = 5.0

    def predict(solution: np.ndarray) -> np.ndarray:
        return np.asarray([
            [float(np.dot(design[sample_index, axis], solution))
             for axis in range(fit_axis_count)]
            for sample_index in range(sample_count)
        ])

    def solve_ridge(train_mask: np.ndarray, ridge: float,
                    robust_rows: np.ndarray) -> np.ndarray:
        rows = []
        values = []
        if fit_torque_source == "correction":
            # Center each gravity basis on the training set. This makes the
            # fitted gravity increment have zero weighted mean, assigning the
            # observed mean residual to bias instead of allowing large,
            # cancelling gravity and bias terms.
            for axis in range(fit_axis_count):
                local_weights = weights[train_mask] * robust_rows[train_mask, axis]
                weight_sum = float(np.sum(local_weights))
                if weight_sum <= 0.0:
                    raise RuntimeError("no positively weighted correction samples")
                x = design[train_mask, axis, :physical_parameter_count]
                y = target_rows[train_mask, axis]
                x_mean = np.average(x, axis=0, weights=local_weights)
                y_mean = float(np.average(y, weights=local_weights))
                centered_x = x - x_mean
                centered_y = y - y_mean
                for row_index in range(centered_x.shape[0]):
                    scale = math.sqrt(float(local_weights[row_index]))
                    rows.append(centered_x[row_index] * scale)
                    values.append(float(centered_y[row_index]) * scale)
                # The generated C model uses the uncentered physical
                # parameters. Constrain their mean torque change to zero too;
                # otherwise the emitted absolute model could carry a large
                # constant offset that is canceled by the fitted bias.
                constraint_scale = (MEAN_GRAVITY_CONSTRAINT_GAIN *
                                    math.sqrt(weight_sum))
                rows.append(x_mean * constraint_scale)
                values.append(0.0)

            regularized_design = np.zeros(
                (len(rows) + physical_parameter_count, physical_parameter_count), dtype=float
            )
            regularized_target = np.zeros(len(rows) + physical_parameter_count, dtype=float)
            if rows:
                regularized_design[:len(rows)] = np.asarray(rows)
                regularized_target[:len(rows)] = np.asarray(values)
            penalty_scale = math.sqrt(float(ridge))
            for col in range(physical_parameter_count):
                regularized_design[len(rows) + col, col] = penalty_scale / prior_sigma[col]
                regularized_target[len(rows) + col] = penalty_scale * prior[col] / prior_sigma[col]
            physical_solution = _least_squares_givens(regularized_design, regularized_target)

            solution = np.zeros(parameter_count, dtype=float)
            solution[:physical_parameter_count] = physical_solution
            for axis in range(fit_axis_count):
                local_weights = weights[train_mask] * robust_rows[train_mask, axis]
                # With the mean physical correction constrained to zero, the
                # additive bias is the observed weighted mean residual.
                solution[physical_parameter_count + axis] = float(np.average(
                    target_rows[train_mask, axis], weights=local_weights
                ))
            return solution

        for sample_index in np.flatnonzero(train_mask):
            for axis in range(fit_axis_count):
                scale = math.sqrt(float(weights[sample_index] * robust_rows[sample_index, axis]))
                rows.append(design[sample_index, axis] * scale)
                values.append(float(target_rows[sample_index, axis]) * scale)
        regularized_design = np.zeros((len(rows) + parameter_count, parameter_count), dtype=float)
        regularized_target = np.zeros(len(rows) + parameter_count, dtype=float)
        if rows:
            regularized_design[:len(rows)] = np.asarray(rows)
            regularized_target[:len(rows)] = np.asarray(values)
        penalty_scale = math.sqrt(float(ridge))
        for col in range(parameter_count):
            regularized_design[len(rows) + col, col] = penalty_scale / prior_sigma[col]
            regularized_target[len(rows) + col] = penalty_scale * prior[col] / prior_sigma[col]
        return _least_squares_givens(regularized_design, regularized_target)

    def robust_fit(train_mask: np.ndarray, ridge: float) -> tuple[np.ndarray, np.ndarray]:
        robust_rows = np.ones((sample_count, fit_axis_count), dtype=float)
        for _ in range(HUBER_ITERS):
            solution = solve_ridge(train_mask, ridge, robust_rows)
            residual = predict(solution) - target_rows
            for axis in range(fit_axis_count):
                values = residual[train_mask, axis]
                median = float(np.median(values))
                mad = float(np.median(np.abs(values - median)))
                sigma = 1.4826 * mad
                delta = max(HUBER_DELTA_MULT * sigma, 1.0e-6)
                robust_rows[:, axis] = 1.0
                abs_error = np.abs(residual[:, axis])
                mask = train_mask & (abs_error > delta)
                robust_rows[mask, axis] = np.maximum(
                    MIN_ROBUST_WEIGHT, delta / abs_error[mask]
                )
        return solution, robust_rows

    pair_ids = np.asarray([sample.pair_id for sample in paired], dtype=int)
    folds = pair_folds(pair_ids)
    ridge_scores = []
    for ridge in RIDGE_CANDIDATES:
        fold_errors = []
        for train_mask, test_mask in folds:
            solution, _ = robust_fit(train_mask, ridge)
            residual = predict(solution)[test_mask] - target_rows[test_mask]
            fold_errors.append(np.sqrt(np.mean(residual * residual, axis=0)))
        ridge_scores.append((float(np.mean(fold_errors)), ridge, np.mean(fold_errors, axis=0).tolist()))
    _, best_ridge, cv_rmse = min(ridge_scores, key=lambda item: item[0])
    solved, robust_rows = robust_fit(np.ones(sample_count, dtype=bool), best_ridge)

    masses = {}
    coms = {}
    parameter_deltas = []
    prior_fallback_links = []
    for link_index, jid in enumerate(joint_ids):
        col = link_index * 4
        delta_mass = float(solved[col])
        delta_first_moment = np.asarray(solved[col + 1:col + 4], dtype=float)
        if fit_torque_source == "correction":
            base_mass = float(base_masses[link_index])
            base_first_moment = base_mass * np.asarray(base_coms[link_index], dtype=float)
            raw_mass = base_mass + delta_mass
            first_moment = base_first_moment + delta_first_moment
        else:
            raw_mass = delta_mass
            first_moment = delta_first_moment
        mass = max(raw_mass, 1.0e-5)
        com = np.clip(first_moment / mass, -com_bound, com_bound)
        if raw_mass <= 1.0001e-5 or np.any(np.abs(com) >= com_bound * 0.9999):
            mass = float(base_masses[link_index])
            com = np.asarray(base_coms[link_index], dtype=float)
            prior_fallback_links.append(link_names[link_index])
        masses[jid] = mass
        coms[jid] = com
        parameter_deltas.append({"joint_name": link_names[link_index],
                                 "mass_kg": delta_mass,
                                 "first_moment_kg_m": [float(v) for v in delta_first_moment],
                                 "fitted_mass_kg": mass,
                                 "fitted_com_m": [float(v) for v in com]})

    raw_predicted = np.zeros_like(tau_rows)
    for sample_index in range(len(paired)):
        for link_index, jid in enumerate(joint_ids):
            mass = masses[jid]
            first_moment = mass * coms[jid]
            raw_predicted[sample_index] += mass * basis_mass[jid][sample_index]
            for axis in range(3):
                raw_predicted[sample_index] += first_moment[axis] * basis_first_moment[jid][axis][sample_index]
    if fit_torque_source == "correction":
        correction_prediction = predict(solved)
        correction_bias_mapped = np.asarray(solved[len(joint_ids) * 4:], dtype=float)
        fitted_bias_delta = np.zeros(CONTROLLED_COUNT, dtype=float)
        for fit_axis, axis in enumerate(FIT_TAU_AXES):
            scale = float(tau_sign[axis] * tau_scale[axis])
            if abs(scale) < 1.0e-12:
                raise RuntimeError(f"zero torque conversion scale on fitted axis {AXES[axis]}")
            fitted_bias_delta[axis] = correction_bias_mapped[fit_axis] / scale
        full_bias = np.asarray(base_bias[:CONTROLLED_COUNT], dtype=float).copy()
        full_bias += fitted_bias_delta
        fit_bias = correction_bias_mapped
        error = correction_prediction - target_rows
    else:
        fit_bias = np.zeros(fit_axis_count, dtype=float)
        for fit_axis, axis in enumerate(FIT_TAU_AXES):
            weighted_residual = sum(float(weights[i] * robust_rows[i, fit_axis]) *
                                    (tau_rows[i, axis] - raw_predicted[i, axis])
                                    for i in range(len(paired)))
            fit_bias[fit_axis] = weighted_residual / float(np.sum(weights * robust_rows[:, fit_axis]))
        fit_bias = np.clip(fit_bias, -bias_bound, bias_bound)
        full_bias = np.zeros(CONTROLLED_COUNT, dtype=float)
        full_bias[0] = float(np.average(tau_rows[:, 0], weights=weights))
        full_bias[list(FIT_TAU_AXES)] = fit_bias
        raw_predicted[:, FIT_TAU_AXES] += fit_bias
        raw_predicted[:, 0] = full_bias[0]
        error = raw_predicted - tau_rows
    links = []
    for index, jid in enumerate(joint_ids):
        links.append({"joint_id": jid, "joint_name": link_names[index],
                      "mass": masses[jid],
                      "com": [float(v) for v in coms[jid]],
                      "inertia": base[jid][2].tolist()})
    links.append({"joint_id": 7, "joint_name": "Link7", "mass": 0.0,
                  "com": [0.0, 0.0, 0.0], "inertia": np.zeros((3, 3)).tolist()})
    return {
        "backend": "pinocchio",
        "urdf": str(urdf),
        "model_nq": int(model.nq),
        "model_nv": int(model.nv),
        "active_dof": CONTROLLED_COUNT,
        "gravity": gravity.tolist(),
        "tau_scale": tau_scale.tolist(),
        "tau_sign": tau_sign.tolist(),
        "fit_torque_source": fit_torque_source,
        "mit_kp": mit_kp.tolist(),
        "kg_hold": kg_hold.tolist(),
        "base_bias": base_bias.tolist(),
        "bias_correction": ([float(v) for v in fitted_bias_delta]
                             if fit_torque_source == "correction" else None),
        "bias_correction_mapped": ([float(v) for v in correction_bias_mapped]
                                   if fit_torque_source == "correction" else None),
        "parameter_deltas": parameter_deltas if fit_torque_source == "correction" else None,
        "bias": [float(v) for v in full_bias],
        "fit_tau_axes": [AXES[i] for i in FIT_TAU_AXES],
        "excluded_tau_axes": [AXES[i] for i in EXCLUDED_TAU_AXES],
        "links": links,
        "success": not prior_fallback_links and
                  not any(abs(float(v)) >= bias_bound * 0.9999 for v in fit_bias),
        "message": f"prior-regularized DH gravity fit; base_source={base_source}; p0 sign reversed; Link7 fixed zero",
        "base_source": base_source,
        "ridge": float(best_ridge),
        "cv_rmse": [float(v) for v in cv_rmse],
        "huber_iters": HUBER_ITERS,
        "robust_weight_min": float(np.min(robust_rows)),
        "prior_fallback_links": prior_fallback_links,
        "boundary_hits": {
            "mass_min": [link_names[i] for i, jid in enumerate(joint_ids)
                         if masses[jid] <= 1.0e-5 * 1.0001],
            "com_bound": [link_names[i] for i, jid in enumerate(joint_ids)
                          if np.any(np.abs(coms[jid]) >= com_bound * 0.9999)],
            "bias_bound": [int(i) for i, value in enumerate(full_bias)
                           if abs(value) >= bias_bound * 0.9999],
        },
        "cost": float(0.5 * np.sum(error * error)),
        "rmse": [float(v) for v in np.sqrt(np.mean(error * error, axis=0))],
        "mae": [float(v) for v in np.mean(np.abs(error), axis=0)],
    }


def write_report(report_dir: Path, paired: list[PairedSample], mit_kp: np.ndarray) -> None:
    with (report_dir / "paired_samples.csv").open("w", newline="", encoding="utf-8") as stream:
        fields = ["pair_id", *[f"target_{a}_rad" for a in AXES],
                  *[f"q_{a}_rad" for a in AXES], *[f"tau_{a}" for a in AXES],
                  *[f"cmd_{a}" for a in AXES],
                  *[f"mit_p_{a}" for a in AXES],
                  *[f"correction_{a}" for a in AXES],
                  *[f"fr_delta_{a}" for a in AXES], "weight", "err_deg", "qdot_rad_s"]
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        for sample in paired:
            row = {"pair_id": sample.pair_id, "weight": sample.weight,
                   "err_deg": sample.err_deg, "qdot_rad_s": sample.qdot_rad_s}
            row.update({f"q_{a}_rad": sample.q_rad[i] for i, a in enumerate(AXES)})
            row.update({f"target_{a}_rad": sample.target_rad[i] for i, a in enumerate(AXES)})
            row.update({f"tau_{a}": sample.tau[i] for i, a in enumerate(AXES)})
            row.update({f"cmd_{a}": sample.cmd[i] for i, a in enumerate(AXES)})
            row.update({f"mit_p_{a}": mit_kp[i] * (sample.target_rad[i] - sample.q_rad[i])
                        for i, a in enumerate(AXES)})
            row.update({f"correction_{a}": sample.tau[i] - sample.cmd[i]
                        for i, a in enumerate(AXES)})
            row.update({f"fr_delta_{a}": sample.friction_delta[i] for i, a in enumerate(AXES)})
            writer.writerow(row)


def write_tracking_plot(report_dir: Path, paired: list[PairedSample]) -> Path:
    """Write a dependency-free SVG target-vs-measured scatter plot."""
    output = report_dir / "target_vs_actual.svg"
    width, height = 1200, 760
    cell_w, cell_h = 380, 330
    plot_w, plot_h = 270, 220
    parts = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" viewBox="0 0 {width} {height}">',
        '<rect width="100%" height="100%" fill="white"/>',
        '<style>text{font-family:Arial,sans-serif;fill:#222}.grid{stroke:#ddd;stroke-width:1}.axis{stroke:#444;stroke-width:1.2}.ideal{stroke:#d44;stroke-width:1.5;stroke-dasharray:6 4}.point{fill:#2878b5;fill-opacity:.68}</style>',
        '<text x="600" y="32" text-anchor="middle" font-size="22" font-weight="bold">Target vs measured position (paired fit samples)</text>',
    ]
    for index, name in enumerate(AXES):
        col, row = index % 3, index // 3
        x0, y0 = 45 + col * cell_w, 70 + row * cell_h
        target = np.asarray([sample.target_rad[index] for sample in paired], dtype=float)
        actual = np.asarray([sample.q_rad[index] for sample in paired], dtype=float)
        error = actual - target
        rmse_deg = math.degrees(float(np.sqrt(np.mean(error * error))))
        low = min(float(np.min(target)), float(np.min(actual)))
        high = max(float(np.max(target)), float(np.max(actual)))
        padding = max((high - low) * 0.08, math.radians(1.0))
        lo, hi = low - padding, high + padding
        px0, py0 = x0 + 55, y0 + 42
        sx = plot_w / (hi - lo)
        sy = plot_h / (hi - lo)
        parts.append(f'<text x="{x0 + cell_w / 2:.1f}" y="{y0 + 20}" text-anchor="middle" font-size="17" font-weight="bold">{name}: RMSE {rmse_deg:.2f} deg</text>')
        for tick in range(5):
            value = lo + (hi - lo) * tick / 4.0
            x = px0 + plot_w * tick / 4.0
            y = py0 + plot_h - plot_h * tick / 4.0
            parts.append(f'<line class="grid" x1="{x:.2f}" y1="{py0}" x2="{x:.2f}" y2="{py0 + plot_h}"/>')
            parts.append(f'<line class="grid" x1="{px0}" y1="{y:.2f}" x2="{px0 + plot_w}" y2="{y:.2f}"/>')
            parts.append(f'<text x="{x:.2f}" y="{py0 + plot_h + 18}" text-anchor="middle" font-size="11">{value:.2f}</text>')
            parts.append(f'<text x="{px0 - 8}" y="{y + 4:.2f}" text-anchor="end" font-size="11">{value:.2f}</text>')
        parts.append(f'<line class="axis" x1="{px0}" y1="{py0 + plot_h}" x2="{px0 + plot_w}" y2="{py0 + plot_h}"/>')
        parts.append(f'<line class="axis" x1="{px0}" y1="{py0}" x2="{px0}" y2="{py0 + plot_h}"/>')
        parts.append(f'<line class="ideal" x1="{px0}" y1="{py0 + plot_h}" x2="{px0 + plot_w}" y2="{py0}"/>')
        parts.append(f'<text x="{px0 + plot_w / 2:.1f}" y="{py0 + plot_h + 38}" text-anchor="middle" font-size="12">Target position (rad)</text>')
        parts.append(f'<text x="{x0 + 12}" y="{py0 + plot_h / 2:.1f}" text-anchor="middle" font-size="12" transform="rotate(-90 {x0 + 12} {py0 + plot_h / 2:.1f})">Measured position (rad)</text>')
        for tx, qx in zip(target, actual):
            x = px0 + (float(tx) - lo) * sx
            y = py0 + plot_h - (float(qx) - lo) * sy
            parts.append(f'<circle class="point" cx="{x:.2f}" cy="{y:.2f}" r="3.2"/>')
    parts.append('</svg>')
    output.write_text("\n".join(parts), encoding="utf-8")
    return output


def _c_float(value: float) -> str:
    return f"{float(value):.9e}f"


def _c_array(values: tuple[float, ...] | list[float] | np.ndarray) -> str:
    return "{" + ", ".join(_c_float(v) for v in values) + "}"


def _least_squares_givens(matrix: np.ndarray, vector: np.ndarray) -> np.ndarray:
    """Solve a small dense least-squares problem without platform BLAS/SVD."""
    a = np.array(matrix, dtype=float, copy=True)
    b = np.array(vector, dtype=float, copy=True)
    rows, cols = a.shape
    r = np.zeros((cols, cols), dtype=float)
    z = np.zeros(cols, dtype=float)
    for row in range(rows):
        work = a[row].copy()
        beta = float(b[row])
        for col in range(cols):
            left = r[col, col]
            right = work[col]
            radius = math.hypot(left, right)
            if radius == 0.0:
                continue
            cosine = left / radius
            sine = right / radius
            r[col, col] = radius
            for tail in range(col + 1, cols):
                old_r = r[col, tail]
                old_work = work[tail]
                r[col, tail] = cosine * old_r + sine * old_work
                work[tail] = -sine * old_r + cosine * old_work
            old_z = z[col]
            z[col] = cosine * old_z + sine * beta
            beta = -sine * old_z + cosine * beta
    solution = np.zeros(cols, dtype=float)
    for row in range(cols - 1, -1, -1):
        diagonal = r[row, row]
        if abs(diagonal) < 1.0e-12:
            raise RuntimeError("gravity fit design matrix is rank deficient")
        tail_sum = sum(r[row, col] * solution[col] for col in range(row + 1, cols))
        solution[row] = (z[row] - tail_sum) / diagonal
    return solution


def write_c_model(model_dir: Path, fit: dict) -> Path:
    """Write a link_c_t_init compatible with Arm_Register/c_robotics.c."""
    if len(fit["links"]) != JOINT_COUNT:
        raise RuntimeError(f"fit returned {len(fit['links'])} links; c_robotics requires {JOINT_COUNT}")
    model_dir.mkdir(parents=True, exist_ok=True)
    source = model_dir / DEFAULT_C_NAME
    lines = [
        '#include "c_robotics.h"',
        "",
        "/* Generated by fit_master_gravity_components.py. */",
        "/* Standalone output only; not automatically embedded into firmware. */",
        "/* Kinematics/limits match gravity_alg.c; mass/COM come from the fit. */",
        "const link_c_t_init g_mini7_gravity_link_init = {",
        "    .DH_form = {",
    ]
    for row in C_DH_FORM:
        lines.append(f"        {_c_array(row)},")
    lines.extend(["    },", "    .centroid = {"])
    for link in fit["links"]:
        lines.append(f"        {_c_array(link['com'])},")
    lines.extend(["    },", "    .inertia = {"])
    for link in fit["links"]:
        matrix = np.asarray(link["inertia"], dtype=float).reshape(-1)
        lines.append(f"        {_c_array(matrix)},")
    lines.extend([
        "    },",
        f"    .offset = {_c_array(C_OFFSETS)},",
        f"    .q_min = {_c_array(C_Q_MIN)},",
        f"    .q_max = {_c_array(C_Q_MAX)},",
        "    .mess = {",
    ])
    for link in fit["links"]:
        lines.append(f"        {_c_float(link['mass'])},")
    lines.extend([
        "    },",
        "    .type = {JOINT_R, JOINT_R, JOINT_R, JOINT_R, JOINT_R, JOINT_R, JOINT_R},",
        f"    .gravity = {_c_array(fit['gravity'])},",
        "};",
        "",
        f"const float g_mini7_gravity_bias[{CONTROLLED_COUNT}] = {_c_array(fit['bias'])};",
        "",
        "const link_c_t_init *mini7_gravity_link_init_get(void)",
        "{",
        "    return &g_mini7_gravity_link_init;",
        "}",
        "",
    ])
    source.write_text("\n".join(lines), encoding="utf-8")
    return source


def write_fitted_urdf(output_dir: Path, source_urdf: Path, fit: dict) -> Path:
    """Copy the source URDF and update fitted link mass/COM/inertia in place."""
    output_dir.mkdir(parents=True, exist_ok=True)
    output_path = output_dir / DEFAULT_URDF_NAME
    tree = ET.parse(source_urdf)
    root = tree.getroot()
    links = {link["joint_name"]: link for link in fit["links"]}
    for xml_link in root.findall("link"):
        fitted = links.get(xml_link.attrib.get("name"))
        if fitted is None:
            continue
        inertial = xml_link.find("inertial")
        if inertial is None:
            inertial = ET.SubElement(xml_link, "inertial")
        origin = inertial.find("origin")
        if origin is None:
            origin = ET.SubElement(inertial, "origin")
        origin.set("xyz", " ".join(f"{float(v):.12g}" for v in fitted["com"]))
        origin.set("rpy", "0 0 0")
        mass = inertial.find("mass")
        if mass is None:
            mass = ET.SubElement(inertial, "mass")
        mass.set("value", f"{float(fitted['mass']):.12g}")
        inertia = inertial.find("inertia")
        if inertia is None:
            inertia = ET.SubElement(inertial, "inertia")
        matrix = np.asarray(fitted["inertia"], dtype=float).reshape(3, 3)
        for name, value in (("ixx", matrix[0, 0]), ("ixy", matrix[0, 1]),
                            ("ixz", matrix[0, 2]), ("iyy", matrix[1, 1]),
                            ("iyz", matrix[1, 2]), ("izz", matrix[2, 2])):
            inertia.set(name, f"{float(value):.12g}")
    tree.write(output_path, encoding="utf-8", xml_declaration=True)
    return output_path


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--log", type=Path, default=DEFAULT_LOG)
    parser.add_argument("--urdf", type=Path, default=DEFAULT_URDF)
    parser.add_argument("--base-source", choices=("c", "urdf"), default="c",
                        help="iteration prior source: current gravity_alg.c parameters or URDF inertials")
    parser.add_argument("--c-source", type=Path, default=DEFAULT_C_SOURCE,
                        help="gravity_alg.c path used when --base-source=c")
    parser.add_argument("--output-dir", type=Path, default=DEFAULT_MODEL_DIR,
                        help="standalone output directory; firmware files are never modified")
    parser.add_argument("--report-dir", type=Path, default=None)
    parser.add_argument("--gravity", default="0,0,-9.81")
    parser.add_argument("--tau-scale", default=",".join(["1"] * CONTROLLED_COUNT))
    parser.add_argument("--tau-sign", default=",".join(["1"] * CONTROLLED_COUNT))
    parser.add_argument("--fit-torque-source",
                        choices=("correction", "corrected_feedback", "feedback", "command"),
                        default="correction",
                        help="fit an additive correction (feedback torque - logged command, default), corrected total feedback, raw feedback, or command")
    parser.add_argument("--mit-kp", default=",".join(str(v) for v in MIT_KP_DEFAULT),
                        help="six active-axis MIT P gains used for corrected_feedback")
    parser.add_argument("--com-bound", type=float, default=2.0)
    parser.add_argument("--bias-bound", type=float, default=20.0)
    parser.add_argument("--allow-single-pass", action="store_true")
    args = parser.parse_args()
    if not args.log.is_absolute():
        args.log = PROJECT_DIR / args.log
    if not args.urdf.is_absolute():
        args.urdf = PROJECT_DIR / args.urdf
    if not args.c_source.is_absolute():
        args.c_source = PROJECT_DIR / args.c_source
    if not args.log.exists():
        raise FileNotFoundError(f"log not found: {args.log}")
    if not args.urdf.exists():
        raise FileNotFoundError(f"URDF not found: {args.urdf}")
    if args.base_source == "c" and not args.c_source.exists():
        raise FileNotFoundError(f"C base model not found: {args.c_source}")

    gravity = parse_vector(args.gravity, 3, "--gravity")
    tau_scale = parse_vector(args.tau_scale, CONTROLLED_COUNT, "--tau-scale")
    tau_sign = parse_vector(args.tau_sign, CONTROLLED_COUNT, "--tau-sign")
    mit_kp = parse_vector(args.mit_kp, CONTROLLED_COUNT, "--mit-kp")
    if args.base_source == "c":
        base_masses, base_coms, base_inertias = load_c_base_parameters(args.c_source)
    else:
        base_masses, base_coms, base_inertias = load_urdf_base_parameters(args.urdf)
    if args.fit_torque_source == "correction" and not args.c_source.exists():
        raise FileNotFoundError(f"C control config required for correction fitting: {args.c_source}")
    if args.c_source.exists():
        kg_hold_values, base_bias_values = load_c_control_parameters(args.c_source)
    elif args.fit_torque_source == "correction":
        raise FileNotFoundError(f"C control config required for correction fitting: {args.c_source}")
    else:
        kg_hold_values = (1.0,) * JOINT_COUNT
        base_bias_values = (0.0,) * JOINT_COUNT
    kg_hold = np.asarray(kg_hold_values[:CONTROLLED_COUNT], dtype=float)
    base_bias = np.asarray(base_bias_values[:CONTROLLED_COUNT], dtype=float)
    if args.fit_torque_source == "correction" and np.any(np.abs(kg_hold[list(FIT_TAU_AXES)]) < 1.0e-8):
        raise ValueError("correction fitting requires non-zero kg_hold on every fitted axis; set --fit-torque-source to feedback/command or fix the C config")
    samples, sample_stats = load_samples(args.log)
    paired, pair_stats = pair_samples(samples, args.allow_single_pass)
    if len(paired) < 20:
        raise RuntimeError(f"only {len(paired)} usable paired samples; need at least 20")
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    report_dir = args.report_dir or DEFAULT_REPORT_ROOT / stamp
    report_dir.mkdir(parents=True, exist_ok=True)
    write_report(report_dir, paired, mit_kp)
    tracking_plot = write_tracking_plot(report_dir, paired)
    fit_exception = None
    try:
        fit = fit_with_pinocchio(paired, args.urdf, gravity, tau_scale, tau_sign,
                                 args.fit_torque_source,
                                 mit_kp,
                                 kg_hold, base_bias,
                                 args.com_bound, args.bias_bound,
                                 base_masses, base_coms, base_inertias, args.base_source)
    except (RuntimeError, ValueError, ArithmeticError) as exc:
        fit_exception = str(exc)
        fallback_links = []
        for index in range(IDENTIFIED_LINK_COUNT):
            fallback_links.append({
                "joint_id": index + 1,
                "joint_name": f"Link{index + 1}",
                "mass": float(base_masses[index]),
                "com": [float(v) for v in base_coms[index]],
                "inertia": np.asarray(base_inertias[index], dtype=float).reshape(3, 3).tolist(),
            })
        fallback_links.append({"joint_id": 7, "joint_name": "Link7", "mass": 0.0,
                               "com": [0.0, 0.0, 0.0], "inertia": np.zeros((3, 3)).tolist()})
        fit = {
            "backend": "pinocchio",
            "urdf": str(args.urdf),
            "model_nq": None,
            "model_nv": None,
            "active_dof": CONTROLLED_COUNT,
            "gravity": gravity.tolist(),
            "tau_scale": tau_scale.tolist(),
            "tau_sign": tau_sign.tolist(),
            "fit_torque_source": args.fit_torque_source,
            "mit_kp": mit_kp.tolist(),
            "kg_hold": kg_hold.tolist(),
            "base_bias": base_bias.tolist(),
            "bias": base_bias.tolist(),
            "bias_correction": [0.0] * CONTROLLED_COUNT,
            "bias_correction_mapped": [0.0] * len(FIT_TAU_AXES),
            "parameter_deltas": None,
            "fit_tau_axes": [AXES[i] for i in FIT_TAU_AXES],
            "excluded_tau_axes": [AXES[i] for i in EXCLUDED_TAU_AXES],
            "links": fallback_links,
            "success": False,
            "message": f"fit failed; baseline parameters emitted: {fit_exception}",
            "base_source": args.base_source,
            "ridge": None,
            "cv_rmse": None,
            "prior_fallback_links": [f"Link{i + 1}" for i in range(IDENTIFIED_LINK_COUNT)],
            "boundary_hits": {"mass_min": [], "com_bound": [], "bias_bound": []},
            "rmse": None,
            "mae": None,
        }
    fit.update({"input_log": str(args.log), "sample_stats": sample_stats, "pair_stats": pair_stats,
                "firmware_embedded": False,
                "tracking_plot": str(tracking_plot),
                "notes": ["Generated C exposes g_mini7_gravity_link_init for Arm_Register/c_robotics.c.",
                          "Outputs are standalone; no firmware source/header/CMake file is modified.",
                          f"Iteration prior source: {args.base_source}.",
                          f"Fit torque source: {args.fit_torque_source}.",
                          "correction mode fits an additive model correction from feedback torque minus the logged command (the position-loop shortfall), then adds that correction to the C base model.",
                          "MIT D torque is ignored under the static-sample assumption; the sampler's qdot stability gate still must be satisfied in practice.",
                          "The command source is the logged target_torque; raw feedback remains available as an explicit alternative.",
                          "p6 is held/recorded but has no fitted torque in the current sampler.",
                          "Verify motor-side to joint-side torque conversion before trusting the fit."]})
    (report_dir / "fit_summary.json").write_text(json.dumps(fit, indent=2, ensure_ascii=False), encoding="utf-8")
    source = write_c_model(args.output_dir, fit)
    fitted_urdf = write_fitted_urdf(args.output_dir, args.urdf, fit)
    print(f"fit_success={fit['success']}")
    print(f"report_dir={report_dir}")
    print(f"tracking_plot={tracking_plot}")
    print(f"generated_source={source}")
    print(f"generated_urdf={fitted_urdf}")
    print(f"paired_samples={len(paired)}")
    print(f"rmse={fit['rmse']}")
    if not fit["success"]:
        print("fit_status=FAILED; generated C model is diagnostic only and should not be deployed")
        print(f"failure_reason={fit['message']}")
        print(f"prior_fallback_links={fit['prior_fallback_links']}")
        print(f"boundary_hits={fit['boundary_hits']}")
        if fit_exception:
            print(f"fit_exception={fit_exception}")
        return 2
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (FileNotFoundError, RuntimeError, ValueError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        raise SystemExit(2)
