#!/usr/bin/env python3
"""Stamp a staged Voidwright package with deterministic source provenance."""
import argparse
import hashlib
import re
from pathlib import Path


PROVENANCE_RELATIVE_PATH = Path("Data/Scripts/Voidwright/Core/VehicleClearanceBuildInfo.cs")
REVISION_RE = re.compile(r"^[0-9a-f]{7,64}$")


def package_source_digest(package_root):
    """Hash the staged package inputs, excluding this generated file itself."""
    package_root = Path(package_root)
    digest = hashlib.sha256()
    files = sorted(path for path in package_root.rglob("*")
                   if path.is_file() and path.relative_to(package_root) != PROVENANCE_RELATIVE_PATH)
    if not files:
        raise ValueError("package contains no files to identify")
    for path in files:
        relative = path.relative_to(package_root).as_posix().encode("utf-8")
        content = path.read_bytes()
        digest.update(len(relative).to_bytes(4, "big"))
        digest.update(relative)
        digest.update(len(content).to_bytes(8, "big"))
        digest.update(content)
    return digest.hexdigest()


def generate_build_provenance(package_root, source_revision):
    if not REVISION_RE.fullmatch(source_revision or ""):
        raise ValueError("source revision must be a 7-64 character lowercase git object ID")
    package_root = Path(package_root)
    digest = package_source_digest(package_root)
    target = package_root / PROVENANCE_RELATIVE_PATH
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_text(
        "namespace Voidwright.Core\n{\n"
        "    public static class VehicleClearanceBuildInfo\n    {\n"
        f'        public const string SourceBuildHash = "git:{source_revision}";\n'
        f'        public const string SourceArtifactHash = "sha256:{digest}";\n'
        "    }\n}\n",
        encoding="utf-8")
    return digest


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("package_root", type=Path)
    parser.add_argument("source_revision")
    args = parser.parse_args()
    print("sha256:" + generate_build_provenance(args.package_root, args.source_revision))


if __name__ == "__main__":
    main()
