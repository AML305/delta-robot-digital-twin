"""Delta nominal FK/IK ported from the user's MATLAB routines.

Input angles: degrees. Input/output coordinates: millimetres.
The returned (x, y, z) follows MATLAB's nominal kinematic frame;
it is NOT automatically the URDF moving_platform origin or physical TCP.
This is a nominal model, not calibrated machine geometry.
"""
from dataclasses import dataclass
import math


class KinematicsError(ValueError):
    """No valid numerical solution under the MATLAB branch convention."""


@dataclass(frozen=True)
class DeltaParameters:
    Wb: float = 94.0
    Up: float = 37.5
    L: float = 180.28
    lower_length: float = 382.0
    h: float = 32.0


DEFAULT = DeltaParameters()


def _finite(*values):
    if not all(math.isfinite(v) for v in values):
        raise KinematicsError("Non-finite input")


def forward_kinematics(theta1_deg, theta2_deg, theta3_deg, params=DEFAULT):
    """Return nominal XYZ (mm) for the same branch selected by MATLAB FK."""
    _finite(theta1_deg, theta2_deg, theta3_deg)
    Wb, Up, L, lower, h = params.Wb, params.Up, params.L, params.lower_length, params.h
    t1, t2, t3 = (math.radians(v) for v in (theta1_deg, theta2_deg, theta3_deg))
    Sp, Wp = math.sqrt(3.0)*Up, Up/2.0
    x1, y1, z1 = 0.0, -Wb-L*math.cos(t1)+Up, h+L*math.sin(t1)
    x2 = math.sqrt(3.0)/2.0*(Wb+L*math.cos(t2))-Sp/2.0
    y2, z2 = 0.5*(Wb+L*math.cos(t2))-Wp, h+L*math.sin(t2)
    x3 = -math.sqrt(3.0)/2.0*(Wb+L*math.cos(t3))+Sp/2.0
    y3, z3 = 0.5*(Wb+L*math.cos(t3))-Wp, h+L*math.sin(t3)
    a1, b1, c1 = 2*(x1-x2), 2*(y1-y2), 2*(z1-z2)
    a2, b2, c2 = 2*(x1-x3), 2*(y1-y3), 2*(z1-z3)
    d1 = x1*x1+y1*y1+z1*z1-x2*x2-y2*y2-z2*z2
    d2 = x1*x1+y1*y1+z1*z1-x3*x3-y3*y3-z3*z3
    determinant = a1*b2-a2*b1
    if abs(determinant) < 1e-12:
        raise KinematicsError("Singular FK linear elimination (Delta=0)")
    f1 = (d1*b2-d2*b1)/determinant
    f2 = -(c1*b2-c2*b1)/determinant
    f3 = (a1*d2-a2*d1)/determinant
    f4 = -(a1*c2-a2*c1)/determinant
    A = f2*f2+f4*f4+1.0
    B = 2*f2*(f1-x1)+2*f4*(f3-y1)-2*z1
    C = (f1-x1)**2+(f3-y1)**2+z1*z1-lower*lower
    disc = B*B-4*A*C
    if disc < -1e-9:
        raise KinematicsError("No real FK position")
    disc = max(0.0, disc)
    z_plus = (-B+math.sqrt(disc))/(2*A)
    z_minus = (-B-math.sqrt(disc))/(2*A)
    # MATLAB chooses lower negative branch; if neither is negative it falls through to z_minus.
    if z_plus < 0 and z_minus < 0:
        z = min(z_plus, z_minus)
    elif z_plus < 0:
        z = z_plus
    else:
        z = z_minus
    return (f1+f2*z, f3+f4*z, z)


def _inverse_branch(x, y, z, params):
    Wb, Up, L, lower, zB = params.Wb, params.Up, params.L, params.lower_length, params.h
    sq = lower*lower-x*x
    if sq < -1e-9:
        raise KinematicsError("Target outside lower rod transverse reach")
    radius = math.sqrt(max(0.0, sq))
    yB = -Wb
    yP = y-Up
    dy = yP-yB
    dz = z-zB
    d = math.hypot(dy, dz)
    if d > L+radius+1e-9 or d < abs(L-radius)-1e-9 or d < 1e-6:
        raise KinematicsError("No real IK circle intersection")
    a = (L*L-radius*radius+d*d)/(2*d)
    chord_sq = L*L-a*a
    if chord_sq < -1e-9:
        raise KinematicsError("Negative IK chord square")
    chord = math.sqrt(max(0.0, chord_sq))
    yc = yB+a*dy/d
    zc = zB+a*dz/d
    candidates = [(yc+chord*dz/d, zc-chord*dy/d),
                  (yc-chord*dz/d, zc+chord*dy/d)]
    candidate = next(((ya, za) for ya, za in candidates if ya < yB), None)
    if candidate is None:
        raise KinematicsError("No IK solution in MATLAB elbow branch (yA<yB)")
    ya, za = candidate
    sin_theta = (za-zB)/L
    if abs(sin_theta) > 1+1e-9:
        raise KinematicsError("Invalid IK asin")
    return math.degrees(math.asin(max(-1, min(1, sin_theta))))


def inverse_kinematics(x_mm, y_mm, z_mm, params=DEFAULT):
    """Return angles in degrees; selected using MATLAB yA<yB elbow convention."""
    _finite(x_mm, y_mm, z_mm)
    s3 = math.sqrt(3)/2.0
    x2, y2 = -0.5*x_mm+s3*y_mm, -s3*x_mm-0.5*y_mm
    x3, y3 = -0.5*x_mm-s3*y_mm, s3*x_mm-0.5*y_mm
    return (_inverse_branch(x_mm, y_mm, z_mm, params),
            _inverse_branch(x2, y2, z_mm, params),
            _inverse_branch(x3, y3, z_mm, params))


if __name__ == "__main__":
    print("MATLAB nominal model round-trip (degrees/mm)")
    for angles in [(0, 0, 0), (10, 10, 10), (-20, -10, 5), (20, 25, 18), (-40, -40, -40)]:
        xyz = forward_kinematics(*angles)
        recovered = inverse_kinematics(*xyz)
        error = max(abs(a-b) for a, b in zip(angles, recovered))
        print(f"theta={angles}  FK={tuple(round(v, 4) for v in xyz)}  "
              f"IK={tuple(round(v, 6) for v in recovered)}  max_error={error:.3g} deg")
        assert error < 1e-6
    print("PASS: 5/5 numerical round trips (not physical calibration)")
