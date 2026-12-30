#!/usr/bin/env python3
"""Compare compiled DH FK against the supplied XML chain; verify closed-form IK.
Run: python3 tests/verify_model.py PATH_TO_KINEMATICS_PROBE
Requires NumPy. Does not require ROS, SciPy or Gazebo.
"""
from pathlib import Path
import argparse
import subprocess
import xml.etree.ElementTree as ET
import numpy as np

PACKAGE = Path(__file__).resolve().parents[1]
D = np.array([.1625, 0., 0., .1333, .0997, .0996])
A = np.array([0., -.425, -.3922, 0., 0., 0.])
ALPHA = np.array([np.pi / 2, 0., 0., np.pi / 2, -np.pi / 2, 0.])


def rotation(axis, angle):
    """Return a right-handed 3x3 elementary rotation."""
    c, s = np.cos(angle), np.sin(angle)
    if axis == 0:
        return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])
    if axis == 1:
        return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def homogeneous(rot=None, xyz=None):
    """Assemble a rigid transform without assuming the DH convention."""
    result = np.eye(4)
    if rot is not None:
        result[:3, :3] = rot
    if xyz is not None:
        result[:3, 3] = xyz
    return result


def xml_fk(joints):
    """Direct URDF origin (Rz Ry Rx), followed by its local joint rotation."""
    root = ET.parse(PACKAGE / 'urdf/ur5e.urdf.xacro').getroot()
    transform = homogeneous(xyz=[4, 0, 0])
    for joint, angle in zip((j for j in root.findall('joint') if j.get('type') == 'revolute'), joints):
        origin = joint.find('origin')
        roll, pitch, yaw = map(float, origin.get('rpy').split())
        xyz = list(map(float, origin.get('xyz').split()))
        origin_rotation = rotation(2, yaw) @ rotation(1, pitch) @ rotation(0, roll)
        transform = transform @ homogeneous(origin_rotation, xyz) @ homogeneous(rotation(2, angle))
    return transform @ homogeneous(rotation(2, np.pi), [0, 0, .01])


def dh(index, angle):
    """Classical DH transform used only for checking the report's algebra."""
    return (homogeneous(rotation(2, angle), [0, 0, D[index]])
            @ homogeneous(xyz=[A[index], 0, 0]) @ homogeneous(rotation(0, ALPHA[index])))


def dh_fk(joints):
    """Internal DH base to flange, excluding world and glove transforms."""
    transform = np.eye(4)
    for index, angle in enumerate(joints):
        transform = transform @ dh(index, angle)
    return transform


def analytical_ik(target):
    """Eight regular branches from the equations in report.tex.
    Singular wrists are intentionally left to the seeded numerical solver.
    """
    p05 = target[:3, 3] - D[5] * target[:3, 2]
    radial = np.hypot(p05[0], p05[1])
    solutions = []
    if radial < abs(D[3]):
        return solutions
    phi = np.arctan2(p05[1], p05[0])
    shoulder = np.arcsin(np.clip(D[3] / radial, -1, 1))
    for q1 in (phi + shoulder, phi + np.pi - shoulder):
        c5 = (target[0, 3] * np.sin(q1) - target[1, 3] * np.cos(q1) - D[3]) / D[5]
        if abs(c5) > 1 + 1e-8:
            continue
        for q5 in (np.arccos(np.clip(c5, -1, 1)), -np.arccos(np.clip(c5, -1, 1))):
            if abs(np.sin(q5)) < 1e-7:
                continue
            t16 = np.linalg.inv(dh(0, q1)) @ target
            q6 = np.arctan2(-t16[2, 1] / np.sin(q5), t16[2, 0] / np.sin(q5))
            t14 = t16 @ np.linalg.inv(dh(4, q5) @ dh(5, q6))
            x, y = t14[:2, 3]
            c3 = (x*x + y*y - A[1]**2 - A[2]**2) / (2*A[1]*A[2])
            if abs(c3) > 1 + 1e-8:
                continue
            for q3 in (np.arccos(np.clip(c3, -1, 1)), -np.arccos(np.clip(c3, -1, 1))):
                q2 = np.arctan2(y, x) - np.arctan2(A[2]*np.sin(q3), A[1]+A[2]*np.cos(q3))
                q234 = np.arctan2(t14[1, 0], t14[0, 0])
                q4 = q234 - q2 - q3
                solutions.append(np.array([q1, q2, q3, q4, q5, q6]))
    return solutions


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('probe', type=Path)
    args = parser.parse_args()
    rng = np.random.default_rng(451)
    samples = rng.uniform(-2.8, 2.8, (200, 6))
    text = '\n'.join(' '.join(map(str, row)) for row in samples) + '\n'
    output = subprocess.run([str(args.probe.resolve())], input=text, text=True, capture_output=True, check=True).stdout
    values = np.array([list(map(float, line.split())) for line in output.splitlines()])
    assert values.shape == (200, 12)
    maximum = 0.
    analytic_error = 0.
    for joints, measured in zip(samples, values):
        xml = xml_fk(joints)
        maximum = max(maximum, float(np.max(np.abs(measured[:9].reshape(3, 3) - xml[:3, :3]))), float(np.max(np.abs(measured[9:] - xml[:3, 3]))))
        target = dh_fk(joints)
        solutions = analytical_ik(target)
        assert solutions, 'No regular analytical branch for reachable test pose'
        error = min(float(np.max(np.abs(dh_fk(candidate) - target))) for candidate in solutions)
        analytic_error = max(analytic_error, error)
        assert all(np.max(np.abs(dh_fk(candidate) - target)) < 1e-7 for candidate in solutions)
    assert maximum < 2e-9, maximum  # Supplied URDF rounds two pi/2 rotations.
    assert analytic_error < 1e-7, analytic_error
    print(f'PASS: C++ DH vs independent XML chain, 200 poses; max element error {maximum:.3e}')
    print(f'PASS: analytical IK branches, 200 poses; worst best-branch error {analytic_error:.3e}')


if __name__ == '__main__':
    main()
