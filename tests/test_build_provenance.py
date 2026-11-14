import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import generate_build_provenance


class BuildProvenanceTests(unittest.TestCase):
    def test_stamp_is_reproducible_and_changes_with_staged_package_inputs(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            script = root / "Data/Scripts/Voidwright/Example.cs"
            script.parent.mkdir(parents=True)
            script.write_text("class Example {}\n")
            (root / "modinfo.sbmi").write_text("fixture metadata\n")

            digest = generate_build_provenance.generate_build_provenance(root, "a" * 40)
            provenance_path = root / generate_build_provenance.PROVENANCE_RELATIVE_PATH
            first_stamp = provenance_path.read_text()
            self.assertIn('SourceBuildHash = "git:' + "a" * 40 + '"', first_stamp)
            self.assertIn('SourceArtifactHash = "sha256:' + digest + '"', first_stamp)

            self.assertEqual(generate_build_provenance.generate_build_provenance(root, "a" * 40), digest)
            self.assertEqual(provenance_path.read_text(), first_stamp)

            (root / "modinfo.sbmi").write_text("changed package metadata\n")
            changed_digest = generate_build_provenance.generate_build_provenance(root, "b" * 40)
            self.assertNotEqual(changed_digest, digest)
            self.assertIn(changed_digest, provenance_path.read_text())

    def test_rejects_non_git_revision(self):
        with tempfile.TemporaryDirectory() as directory:
            (Path(directory) / "modinfo.sbmi").write_text("fixture metadata\n")
            with self.assertRaisesRegex(ValueError, "git object ID"):
                generate_build_provenance.generate_build_provenance(directory, "not-a-revision")

    def test_mod_build_stamps_after_package_assembly_and_before_script_compile(self):
        script = (Path(__file__).resolve().parents[1] / "scripts/build-mod.sh").read_text()
        self.assertLess(script.index("generate_build_provenance.py"),
                        script.index("tools/ModScriptCompileCheck/ModScriptCompileCheck.csproj"))


if __name__ == "__main__":
    unittest.main()
