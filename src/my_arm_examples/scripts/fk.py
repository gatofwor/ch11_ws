#!/usr/bin/env python3
"""Analytical forward kinematics for the default Chapter 11 geometry."""

import argparse
from math import sin, cos


def fk(yaw, shoulder, elbow, wrist):
    angles = (shoulder, shoulder + elbow, shoulder + elbow + wrist)
    lengths = (0.25, 0.22, 0.09)
    r = sum(length * sin(q) for length, q in zip(lengths, angles))
    z = 0.13 + sum(length * cos(q) for length, q in zip(lengths, angles))
    return r * cos(yaw), r * sin(yaw), z


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description='Angles in radians, XYZ in world (m)')
    parser.add_argument('angles', type=float, nargs=4)
    print('world -> ee_link  x={:.6f} y={:.6f} z={:.6f} m'.format(*fk(*parser.parse_args().angles)))
