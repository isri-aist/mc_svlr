#!/usr/bin/env python3
"""Convert a mc_hand_eye_calib_controller result into SVLR's ``eye_in_hand``.

The controller logs its result after ``For mc_rtc:`` as YAML::

    translation: [x, y, z]
    rotation: [w, x, y, z]

That is the camera optical frame relative to ``wrist_3_link`` (the frame of
``/current_pose``), in SpaceVecAlg's convention: the rotation is the transpose
of the usual one, so its quaternion is the conjugate. SVLR expects the usual
convention as ``{x, y, z, w}``. This script negates x, y, z and reorders.

The translation is copied as is. The gripper length is not part of the camera
calibration: pass ``--tcp-length`` to also print ``command_to_tcp_local_m``.

Usage::

    python3 scripts/handeye_to_svlr.py --tcp-length 0.23 < calib.log
    python3 scripts/handeye_to_svlr.py "translation: [...]  rotation: [...]"
"""

from __future__ import annotations

import argparse
import json
import math
import re
import sys

_FIELD = r'"?{}"?\s*:\s*\[([^\]]*)\]'

# The current hand-tuned mount: camera rotated 180 deg about the wrist's z.
EXPECTED_XYZW = (0.0, 0.0, 1.0, 0.0)
WARN_DEG = 15.0


def find_result(text: str) -> dict:
    """The last ``translation: [...]`` and ``rotation: [...]`` (YAML or JSON)."""
    result = {}
    for key in ("translation", "rotation"):
        matches = re.findall(_FIELD.format(key), text)
        if not matches:
            raise SystemExit(f"No '{key}: [...]' found in the input")
        result[key] = [float(v) for v in matches[-1].split(",") if v.strip()]
    return result


def to_svlr(result: dict) -> dict:
    translation = result["translation"]
    if len(translation) != 3 or len(result["rotation"]) != 4:
        raise SystemExit("translation must have 3 values and rotation 4 [w, x, y, z]")
    w, x, y, z = result["rotation"]
    norm = math.sqrt(w * w + x * x + y * y + z * z)
    if norm < 1e-9:
        raise SystemExit("rotation is not a quaternion")
    # Conjugate: SpaceVecAlg rotation -> usual rotation.
    quat = [-x / norm, -y / norm, -z / norm, w / norm]
    # q and -q are the same rotation: pick the sign closest to the old mount.
    if sum(q * e for q, e in zip(quat, EXPECTED_XYZW, strict=True)) < 0:
        quat = [-q for q in quat]
    qx, qy, qz, qw = (0.0 if abs(q) < 1e-12 else q for q in quat)
    return {
        "camera_frame": "camera_color_optical_frame",
        "translation": {
            k: round(v, 5) for k, v in zip("xyz", translation, strict=True)
        },
        "rotation": {
            k: round(v, 6) for k, v in zip("xyzw", (qx, qy, qz, qw), strict=True)
        },
        "offset": {"x": 0.0, "y": 0.0, "z": 0.0},
    }


def angle_from_expected_deg(rotation: dict) -> float:
    dot = abs(sum(rotation[k] * e for k, e in zip("xyzw", EXPECTED_XYZW, strict=True)))
    return math.degrees(2 * math.acos(min(1.0, dot)))


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument(
        "result", nargs="?", help="JSON block or log text (default: stdin)"
    )
    parser.add_argument(
        "--tcp-length",
        type=float,
        help="flange (wrist_3_link) to grasp point along the tool axis, in m",
    )
    args = parser.parse_args()

    eye_in_hand = to_svlr(find_result(args.result or sys.stdin.read()))
    snippet = {"eye_in_hand": eye_in_hand}
    if args.tcp_length is not None:
        snippet["command_to_tcp_local_m"] = [0.0, 0.0, args.tcp_length]
    print(json.dumps(snippet, indent=2)[1:-1].strip("\n") + ",")

    angle = angle_from_expected_deg(eye_in_hand["rotation"])
    print(
        f"\n# Rotation is {angle:.1f} deg from the old (0, 0, 1, 0).", file=sys.stderr
    )
    if angle > WARN_DEG:
        print(
            f"# WARNING: more than {WARN_DEG:.0f} deg: check the solve converged "
            "before using it.",
            file=sys.stderr,
        )


if __name__ == "__main__":
    main()
