"""Replay a recorded scan (recordings/*.dsrec) through the reconstruction, printing what tracking sees.

    python replay.py recordings/session_....dsrec [--export out.stl]
"""
import struct
import sys
import tempfile

import numpy as np

import server  # for parse_frame
from recon import Reconstructor


def frames(path):
    with open(path, "rb") as f:
        while True:
            head = f.read(4)
            if len(head) < 4:
                return
            (n,) = struct.unpack("<I", head)
            data = f.read(n)
            if len(data) < n:
                return
            yield data


def main():
    path = sys.argv[1]
    calib = sys.argv[sys.argv.index("--calib") + 1] if "--calib" in sys.argv else tempfile.mktemp()
    r = Reconstructor(calib)
    start = int(sys.argv[sys.argv.index("--start") + 1]) if "--start" in sys.argv else 0
    for i, data in enumerate(frames(path)):
        if i < start:
            continue
        header, depth, rgb, _ = server.parse_frame(data)
        st = r.process(header, depth, rgb)
        valid = depth[depth > 0]
        med = np.median(valid) / header.get("depthScale", 10000) if valid.size else 0
        print(f"{i:4d} {st['tracking']:>16} fit={st['fitness']:.2f} valid={r.valid_frac:.2f} "
              f"median={med:.3f}m ms={st['ms']} gyro={st.get('calib')} "
              f"K=({header['fx']:.0f},{header['fy']:.0f},{header['cx']:.0f},{header['cy']:.0f}) {depth.shape}")
    if "--export" in sys.argv:
        print(r.export(sys.argv[sys.argv.index("--export") + 1]))


if __name__ == "__main__":
    main()
