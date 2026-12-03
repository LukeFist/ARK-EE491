"""The capsule's shape, in metres, read off the ruler photos.

Source: ~/Downloads/capsule-measurements (IMG_3006 to IMG_3017, 22 Sep 2026).
Every number here came from a ruler in a phone photo, so each one carries a
few millimetres of error. MAX_DIAMETER_M is the one that matters: range from
apparent size scales directly with it, so a 5 mm error is a 2.3% range error.
Measure it with calipers and put the real value here (see OPEN_ITEMS.md).

Frame: z up, origin at the centre of the joint plane where the blue shell
meets the white heat shield. The heat shield is below (z < 0).

Pure Python on purpose: Blender's interpreter imports this file too.
"""

import math

MAX_DIAMETER_M = 0.220        # IMG_3014: blue rim across the ruler, 0.08 in to 8.74 in

# White heat shield (below the joint)
SHIELD_BAND_H = 0.013         # vertical band under the joint, IMG_3016
SHIELD_CONE_HALF_ANGLE = 45.0 # degrees; the photos give 43, 45 is the usual KRUPS cone
NOSE_DIAMETER = 0.087         # flat end, IMG_3017 (cm scale, 8.45 cm textured disc plus rim)

# Blue back shell (above the joint)
SHELL_LIP_H = 0.008           # short vertical lip above the joint, IMG_3015
SHELL_CAP_BASE_R = 0.108      # the dome starts just inside the lip
SHELL_CAP_H = 0.058           # dome height above the lip, IMG_3015 and IMG_3012 ratio

R = MAX_DIAMETER_M / 2.0
R_NOSE = NOSE_DIAMETER / 2.0
CONE_H = (R - R_NOSE) / math.tan(math.radians(SHIELD_CONE_HALF_ANGLE))
Z_NOSE = -(SHIELD_BAND_H + CONE_H)
Z_LIP_TOP = SHELL_LIP_H
Z_APEX = SHELL_LIP_H + SHELL_CAP_H
TOTAL_HEIGHT = Z_APEX - Z_NOSE

# Sphere that the dome is cut from
_CAP_SPHERE_R = (SHELL_CAP_BASE_R ** 2 + SHELL_CAP_H ** 2) / (2.0 * SHELL_CAP_H)
_CAP_SPHERE_Z = Z_APEX - _CAP_SPHERE_R


def dome_r_at(z):
    """Radius of the blue dome at height z (z between the lip top and the apex)."""
    dz = z - _CAP_SPHERE_Z
    return math.sqrt(max(_CAP_SPHERE_R ** 2 - dz * dz, 0.0))


def profile(n_dome=24):
    """Lathe profile from the nose centre to the apex: list of (r, z, part).

    part is "shield" or "shell", used to assign the white and blue materials.
    """
    pts = [
        (0.0, Z_NOSE, "shield"),
        (R_NOSE * 0.97, Z_NOSE, "shield"),
        (R_NOSE, Z_NOSE + 0.0015, "shield"),       # small chamfer on the nose edge
        (R, -SHIELD_BAND_H, "shield"),
        (R, 0.0, "shield"),
        (R, 0.0, "shell"),
        (R, Z_LIP_TOP, "shell"),
        (SHELL_CAP_BASE_R, Z_LIP_TOP, "shell"),
    ]
    # dome arc, evenly spaced in angle on its sphere
    a0 = math.asin(min(SHELL_CAP_BASE_R / _CAP_SPHERE_R, 1.0))
    for i in range(1, n_dome + 1):
        a = a0 * (1.0 - i / n_dome)
        pts.append((_CAP_SPHERE_R * math.sin(a),
                    _CAP_SPHERE_Z + _CAP_SPHERE_R * math.cos(a), "shell"))
    return pts


def dome_features():
    """Dark openings on the blue shell seen in IMG_3010 to IMG_3013.

    Each is (kind, azimuth_deg, z, width_m, height_m). Positions are eyeballed;
    past a few metres they are under one pixel, so they only matter up close.
    """
    zmid = Z_LIP_TOP + 0.45 * SHELL_CAP_H
    return [
        ("round", 0.0, zmid, 0.014, 0.014),
        ("round", 150.0, zmid, 0.014, 0.014),
        ("slot", 75.0, Z_LIP_TOP + 0.25 * SHELL_CAP_H, 0.002, 0.010),
        ("window", 250.0, Z_LIP_TOP + 0.30 * SHELL_CAP_H, 0.030, 0.018),
    ]


def summary():
    return {
        "max_diameter_m": MAX_DIAMETER_M,
        "total_height_m": round(TOTAL_HEIGHT, 4),
        "nose_z_m": round(Z_NOSE, 4),
        "apex_z_m": round(Z_APEX, 4),
        "cone_height_m": round(CONE_H, 4),
    }


if __name__ == "__main__":
    for k, v in summary().items():
        print("{:>16}: {}".format(k, v))
