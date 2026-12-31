"""Synchronize standard B601 models from Seeed, or verify them offline.

    python tools/sync_b601_models.py --latest
    python tools/sync_b601_models.py --check
    python tools/sync_b601_models.py ../reBot-DevArm --check
"""
import argparse
from hashlib import sha256
import json
import os
from pathlib import Path, PurePosixPath
import re
import shutil
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1] / "urdf"
URL = "https://github.com/Seeed-Projects/reBot-DevArm"
ARMS = {"RS": "gripper_end", "DM": "end_link"}
INDEX = "source.json"


def _git(repo, *args):
    return subprocess.check_output(
        ["git", "--no-replace-objects", "-C", repo, *args],
        env={**os.environ, "GIT_NO_LAZY_FETCH": "1"})


def _urdf(arm):
    return f"{arm}/urdf/reBot_Arm_{arm}.urdf"


def _meshes(xml):
    meshes = set()
    for node in xml.iter("mesh"):
        name = node.get("filename", "")
        # Only standard relative STL paths may become installation targets.
        if not re.fullmatch(r"\.\./meshes/(?:[\w.-]+/)*[\w.-]+\.[sS][tT][lL]", name):
            raise ValueError(f"Unexpected B601 mesh path: {name}")
        path = PurePosixPath(name[3:])
        if ".." in path.parts or str(path) != name[3:]:
            raise ValueError(f"Invalid B601 mesh path: {name}")
        meshes.add(str(path))
    if not meshes or len({p.casefold() for p in meshes}) != len(meshes):
        raise ValueError("Missing meshes or conflicting mesh names")
    return sorted(meshes)


def _manifest(root, revision, policy=None):
    hashes = {"SOURCE_LICENSE.txt": sha256((root / "SOURCE_LICENSE.txt").read_bytes()).hexdigest()}
    for arm in ARMS:
        rel = _urdf(arm)
        xml = ET.parse(root / rel).getroot()
        meshes = _meshes(xml)
        print(f"{arm}: {len(meshes)} distinct URDF meshes")
        for key in [rel, *(f"{arm}/{m}" for m in meshes)]:
            hashes[key] = sha256((root / key).read_bytes()).hexdigest()
        if policy:
            other = policy / "models" / arm.lower() / f"b601_{arm.lower()}.urdf"
            tree = ET.parse(other)
            for mesh in tree.iter("mesh"):
                name = mesh.get("filename")
                if name not in meshes or (other.parent / name).read_bytes() != (root / arm / name).read_bytes():
                    raise ValueError(f"PolicyIK mesh differs: {name}")
                mesh.set("filename", "../" + name)
            if ET.canonicalize(ET.tostring(xml), strip_text=True) != ET.canonicalize(
                    ET.tostring(tree.getroot()), strip_text=True):
                raise ValueError(f"PolicyIK {arm} URDF differs")
    return dict(source=URL, revision=revision, license="CERN-OHL-W-2.0", sha256=hashes)


def _stage(repo, revision, stage, *, download):
    """Read only regular blobs at a single commit, never the user's working files."""
    entries = _git(repo, "ls-tree", "--full-tree", "-rz", revision).split(b"\0")
    blobs = {}
    for entry in entries:
        if entry:
            info, name = entry.split(b"\t", 1)
            mode, kind, oid = info.split()
            if mode in (b"100644", b"100755") and kind == b"blob":
                blobs[os.fsdecode(name)] = oid.decode("ascii")

    def download_paths(action, paths):
        # Sparse checkout batches the partial clone's missing blobs. Only use
        # it on our temporary clone, never in a user-supplied repository.
        patterns = "".join(f"/{path}\n" for path in paths)
        cmd = ["git", "-C", repo, "-c", "http.version=HTTP/1.1", "-c", "core.autocrlf=false"]
        args = ["set", "--no-cone"] if action == "set" else ["add"]
        subprocess.run([*cmd, "sparse-checkout", *args, "--stdin"], input=patterns.encode(), check=True)
        if action == "set":
            subprocess.run([*cmd, "checkout", "-q", "main"], check=True)

    models = {}
    for arm in ARMS:
        candidates = [f"{folder}/{arm}/urdf/{prefix}_Arm_{arm}.urdf"
                      for folder in ("reBot_Arm_description", "Rebot_Arm_description")
                      for prefix in ("reBot", "ReBot")]
        models[arm] = next((p for p in candidates if p in blobs), None)
        if not models[arm]:
            raise ValueError(f"No standard {arm} URDF at {revision}")
    if download:
        download_paths("set", [*models.values(), "LICENSE"])
    files = {"SOURCE_LICENSE.txt": "LICENSE"}
    for arm, path in models.items():
        rel = _urdf(arm)
        target = stage / rel
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_bytes(_git(repo, "cat-file", "blob", blobs[path]))
        directory = PurePosixPath(path).parent.parent
        for name in _meshes(ET.parse(target).getroot()):
            files[f"{arm}/{name}"] = str(directory / name)

    missing = set(files.values()) - blobs.keys()
    if missing:
        raise ValueError(f"Missing model asset at {revision}: {min(missing)}")
    if download:
        download_paths("add", [p for p in files.values() if p != "LICENSE"])
    # A single Git process streams all meshes, including on Windows.
    with subprocess.Popen(["git", "--no-replace-objects", "-C", repo, "cat-file", "--batch"],
                          stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                          env={**os.environ, "GIT_NO_LAZY_FETCH": "1"}) as proc:
        for rel, source in files.items():
            oid = blobs[source].encode("ascii")
            proc.stdin.write(oid + b"\n")
            proc.stdin.flush()
            header = proc.stdout.readline().split()
            if len(header) != 3 or header[:2] != [oid, b"blob"]:
                raise ValueError(f"Missing local Git object for {source} at {revision}")
            data = proc.stdout.read(int(header[2]))
            if proc.stdout.read(1) != b"\n" or not data:
                raise ValueError(f"Incomplete asset: {source}")
            target = stage / rel
            target.parent.mkdir(parents=True, exist_ok=True)
            target.write_bytes(data)


def validate_models(stage):
    """Exercise both standard arms with the SDK's real, offline loaders."""
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    try:
        import numpy as np
        import pinocchio as pin
        from reBotArm_control_py.kinematics import get_arm_joint_count, load_robot_model
        from reBotArm_control_py.simulation.model import compare_engines
        from reBotArm_control_py.trajectory.collision import CollisionChecker
    except ImportError as exc:
        raise RuntimeError(f"Model validation requires the SDK and simulation extra: {exc}") from exc
    finally:
        sys.path.pop(0)

    for arm, tcp in ARMS.items():
        path = stage / _urdf(arm)
        model = load_robot_model(str(path))
        fingers = ["gripper_joint1", "gripper_joint2"] if arm == "RS" else ["finger_left", "finger_right"]
        names = [f"joint{i}" for i in range(1, 7)] + fingers
        if (model.nq != 8 or model.nv != 8 or list(model.names)[1:] != names
                or not model.existFrame(tcp) or get_arm_joint_count(model, model.getFrameId(tcp)) != 6):
            raise ValueError(f"Unexpected {arm} joint mapping or TCP")
        zero_limits = model.lowerPositionLimit if arm == "RS" else model.upperPositionLimit
        if (not np.all(zero_limits[1:3] == 0) or not np.all(model.lowerPositionLimit < model.upperPositionLimit)
                or not np.all(np.isfinite(model.lowerPositionLimit + model.upperPositionLimit))):
            raise ValueError(f"Unexpected {arm} joint limits")
        if np.linalg.eigvalsh(pin.crba(model, model.createData(), pin.neutral(model))).min() <= 0:
            raise ValueError(f"Invalid {arm} inertia")
        visual = pin.buildGeomFromUrdf(model, str(path), pin.GeometryType.VISUAL,
                                       package_dirs=[str(path.parent)])
        if not visual.ngeoms or not all(Path(g.meshPath).is_file() for g in visual.geometryObjects):
            raise ValueError(f"Incomplete {arm} visuals")
        CollisionChecker(str(path)).validate(np.zeros(6))
        errors = compare_engines(str(path), model, tcp)
        if not all(np.isfinite(v) and v < 1e-6 for v in errors.values()):
            raise ValueError(f"{arm} Pinocchio/MuJoCo mismatch: {errors}")
        print(f"{arm}: 6 arm axes + 2 slides, visuals, collision and 33 poses verified")


def _install(stage, manifest):
    """Replace only referenced files, with the version record last. Roll back on failure."""
    changes = []
    for rel in [*manifest["sha256"], INDEX]:
        target = ROOT / rel
        if target.resolve() != ROOT.resolve() / rel or target.is_symlink():
            raise ValueError(f"Refusing to overwrite linked path: {target}")
        if not target.is_file() or target.read_bytes() != (stage / rel).read_bytes():
            changes.append(rel)
    backups = stage.parent / "backup"
    installed = []
    try:
        for rel in changes:
            target = ROOT / rel
            if target.exists():
                backup = backups / rel
                backup.parent.mkdir(parents=True, exist_ok=True)
                shutil.copy2(target, backup)
            target.parent.mkdir(parents=True, exist_ok=True)
            os.replace(stage / rel, target)
            installed.append(rel)
    except BaseException:
        for rel in reversed(installed):
            backup = backups / rel
            if backup.exists():
                os.replace(backup, ROOT / rel)
            else:
                (ROOT / rel).unlink()
        raise
    return len(installed)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("checkout", type=Path, nargs="?", help="Local reBot-DevArm Git checkout at the pinned revision")
    parser.add_argument("--latest", action="store_true", help="Fetch Seeed main and update both standard arms")
    parser.add_argument("--check", action="store_true", help="Verify without installing or downloading")
    parser.add_argument("--policy", type=Path, help="Also verify a local PolicyIK checkout")
    args = parser.parse_args(argv)
    if args.latest and (args.checkout or args.check):
        parser.error("Use --latest alone, or [checkout] --check to verify the pinned version")
    if not args.latest and not args.checkout and not args.check:
        parser.error("Use --latest to update or --check to verify the installed files")

    if not args.latest:
        current = json.loads((ROOT / INDEX).read_text(encoding="utf-8"))
        revision = current["revision"]
        if not re.fullmatch("[0-9a-f]{40}", revision):
            raise ValueError("Invalid model revision in source.json")
        if args.check:
            actual = _manifest(ROOT, revision, args.policy)
            if actual != current:
                raise ValueError("Installed models differ from source.json")
            if not args.checkout:
                print("Verified", len(actual["sha256"]), "files at", revision)
                return

    with tempfile.TemporaryDirectory(prefix=".b601-sync-", dir=ROOT.parent) as tmp:
        stage = Path(tmp) / "urdf"
        repo = args.checkout
        if args.latest:
            repo = Path(tmp) / "reBot-DevArm"
            subprocess.run(["git", "-c", "http.version=HTTP/1.1", "clone", "-q", "--filter=blob:none",
                            "--single-branch", "--branch", "main", "--depth=1", "--no-checkout", URL, repo],
                           check=True)
            revision = _git(repo, "rev-parse", "HEAD").decode().strip()
        _stage(repo.resolve(), revision, stage, download=args.latest)
        manifest = _manifest(stage, revision, args.policy)
        if args.check:
            if manifest != current:
                raise ValueError(f"Installed models differ from official revision {revision}")
            print("Verified", len(manifest["sha256"]), "files against", revision)
            return
        (stage / INDEX).write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8", newline="\n")
        validate_models(stage)
        count = _install(stage, manifest)
        print(f"Updated {count} files. Official models at {revision}")


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError, KeyError, RuntimeError, ET.ParseError, subprocess.CalledProcessError) as exc:
        sys.exit(f"Model sync failed: {exc}")
