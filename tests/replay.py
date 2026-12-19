"""Exercise the public CLI with a deterministic revisit and a negative control."""
import math
from pathlib import Path
import random
import struct
import subprocess
import sys
import tempfile


def fixture(root):
    rng = random.Random(42)
    points = [(rng.uniform(-12, 12), rng.uniform(-10, 10), rng.uniform(-2, 3),
               rng.uniform(0, 255), rng.randrange(1 << 24)) for _ in range(3000)]
    with (root / "scan.pcd").open("wb") as f:
        f.write(b"VERSION .7\nFIELDS x y z intensity rgb\nSIZE 4 4 4 4 4\n"
                b"TYPE F F F F F\nCOUNT 1 1 1 1 1\nWIDTH 3000\nHEIGHT 1\n"
                b"POINTS 3000\nDATA binary\n")
        for p in points:
            f.write(struct.pack("<ffffI", *p))
    shifted = bytearray((root / "scan.pcd").read_bytes())
    start = shifted.index(b"DATA binary\n") + len(b"DATA binary\n")
    for i, point in enumerate(points):
        struct.pack_into("<f", shifted, start + 20*i, point[0] + 0.08)
    (root / "drift.pcd").write_bytes(shifted)
    with (root / "frames.txt").open("w") as f:
        for i in range(31):
            x = min(i, 30-i)
            scan = "scan.pcd"
            if i == 30:
                x, scan = 0.08, "drift.pcd"
            f.write(f"{i} {x} 0 0 0 0 0 1 {scan} {scan}\n")
    (root / "single.txt").write_text("0 0 0 0 0 0 0 1 scan.pcd -\n")


def check_maps(binary, root):
    def export(kind, poses, resolution):
        out = root / f"{kind}-{poses}.pcd"
        cmd = [binary, "--loop-dir", root / "out", "--cloud", kind, "--poses", poses,
               "--resolution", str(resolution), "--ascii", "--out", out]
        subprocess.run(cmd, check=True)
        assert subprocess.run(cmd).returncode != 0
        header, data = out.read_text().split("DATA ascii\n")
        assert ("rgb" if kind == "rgb" else "intensity") in header
        return data.splitlines()

    raw = export("geo", "odom", 0)
    fixed = export("geo", "corrected", 0)
    assert len(raw) == len(fixed) == 31 * 3000
    def gap(points):
        return abs(float(points[-3000].split()[0]) - float(points[0].split()[0]))
    assert abs(gap(raw) - 0.08) < 1e-4
    assert gap(fixed) < gap(raw)
    assert 0 < len(export("rgb", "corrected", 0.05)) < len(raw)


def check_all_frames(runner, exporter, root):
    run_dir = root / "dense"
    manifest = root / "dense.txt"
    odom = []
    with manifest.open("w") as f:
        for i in range(105):
            x = 0.0 if i < 10 else 0.08 if i >= 100 else 20.0
            odom.append(x)
            scan = "drift.pcd" if i >= 100 else "scan.pcd"
            color = "-" if i in (12, 93) else scan
            f.write(f"{i * 0.1:.9f} {x} 0 0 0 0 0 1 {scan} {color}\n")
    subprocess.run([runner, manifest, run_dir], check=True)
    index = (run_dir / "frames.csv").read_text().splitlines()[1:]
    trajectory = run_dir / "trajectory_corrected.txt"
    poses = [list(map(float, row.split())) for row in trajectory.read_text().splitlines()]
    assert len(index) == len(poses) == 105
    assert len((run_dir / "keyframes.csv").read_text().splitlines()) == 12
    assert len((run_dir / "loops.csv").read_text().splitlines()) == 2
    assert [int(row.split()[0]) for row in index] == [i // 10 for i in range(105)]

    def export(kind, mode, name):
        out = root / name
        cmd = [exporter, "--loop-dir", run_dir, "--cloud", kind, "--poses", mode,
               "--resolution", "0", "--out", out]
        subprocess.run(cmd, check=True)
        header, data = out.read_bytes().split(b"DATA binary\n", 1)
        sizes = next(line for line in header.splitlines() if line.startswith(b"SIZE "))
        stride = sum(map(int, sizes.split()[1:]))
        assert len(data) == 3000 * stride * (105 if kind == "geo" else 103)
        return [struct.unpack_from("<fff", data, j) for j in range(0, len(data), 3000 * stride)]

    raw = export("geo", "odom", "raw.pcd")
    fixed = export("geo", "corrected", "fixed.pcd")
    rigid = export("geo", "keyframe", "rigid.pcd")
    rgb = iter(export("rgb", "corrected", "color.pcd"))
    assert max(math.dist(a, b) for a, b in zip(fixed, rigid)) > 0.001
    for i, (_, x, y, z, qx, qy, qz, qw) in enumerate(poses):
        a, b, c = raw[i]
        a -= odom[i]
        u, v, w = 2*(qy*c-qz*b), 2*(qz*a-qx*c), 2*(qx*b-qy*a)
        expected = (a+x+qw*u+qy*w-qz*v, b+y+qw*v+qz*u-qx*w, c+z+qw*w+qx*v-qy*u)
        assert math.dist(expected, fixed[i]) < 1e-5, i
        if i not in (12, 93):
            assert math.dist(expected, next(rgb)) < 1e-5, i
    trajectory.write_text(trajectory.read_text().split("\n", 1)[1])
    assert subprocess.run([exporter, "--loop-dir", run_dir, "--cloud", "geo",
                           "--out", root / "bad.pcd"]).returncode != 0
    assert not (root / "bad.pcd").exists()
    (run_dir / "frames.csv").rename(run_dir / "old-index")
    assert export("geo", "corrected", "legacy.pcd") == rigid



def run(binary, root):
    fixture(root)
    cmd = [binary, root / "frames.txt", root / "out", "--keyframes"]
    subprocess.run(cmd, check=True)
    loops = (root / "out/loops.csv").read_text().splitlines()[1:]
    assert len(loops) == 1 and loops[0].split()[:2] == ["30", "0"], loops
    trajectory = (root / "out/trajectory_corrected.txt").read_text().splitlines()
    assert len(trajectory) == 31
    for i, row in enumerate(trajectory):
        values = list(map(float, row.split()))
        assert len(values) == 8 and values[0] == i and all(map(math.isfinite, values))
    assert 0.05 < float(loops[0].split()[7]) < 0.11, loops
    assert abs(float(trajectory[-1].split()[1])) < 0.08, trajectory[-1]
    if len(sys.argv) > 2:
        check_maps(sys.argv[2], root)
        check_all_frames(binary, sys.argv[2], root)
    sentinel = root / "out/keyframes/keep"
    sentinel.write_text("keep")
    assert subprocess.run(cmd).returncode != 0 and sentinel.read_text() == "keep"
    subprocess.run([binary, root / "single.txt", root / "single"], check=True)
    assert len((root / "single/loops.csv").read_text().splitlines()) == 1


if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as tmp:
        run(sys.argv[1], Path(tmp))
