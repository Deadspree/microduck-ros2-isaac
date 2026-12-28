"""Integration checks for robot ownership, direct commands and package discovery."""
import json
from pathlib import Path
import subprocess
import sys
import unittest
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[2]


class RepositoryLayoutTests(unittest.TestCase):
    def test_robot_download_commands_run_directly(self):
        for path, option in (
            ("robots/microduck/scripts/fetch_policies.py", "--lock"),
            ("robots/xgoduck/scripts/fetch_xgoduck.py", "--behaviors"),
        ):
            with self.subTest(command=path):
                result = subprocess.run([sys.executable, str(ROOT/path), "--help"],
                                        capture_output=True, text=True, check=True)
                self.assertIn(option, result.stdout)

    def test_no_root_script_compatibility_layer(self):
        self.assertFalse((ROOT/"scripts").exists())
        self.assertFalse((ROOT/"shared/compatibility.py").exists())

    def test_ros_packages_are_unique_and_grouped_by_robot(self):
        packages = {}
        for path in (ROOT/"ros2_ws/src").rglob("package.xml"):
            name = ET.parse(path).findtext("name")
            self.assertNotIn(name, packages)
            packages[name] = path
            expected = "xgoduck" if name.startswith("xgoduck") else "microduck"
            self.assertEqual(path.relative_to(ROOT/"ros2_ws/src").parts[0], expected)
        self.assertEqual(set(packages), {"microduck_description", "microduck_control_bridge",
                                         "microduck_examples", "xgoduck_bridge", "xgoduck_sim",
                                         "xgoduck_description"})

    def test_legacy_documentation_routes_resolve_to_canonical_sources(self):
        routes = json.loads((ROOT/"docs/.vitepress/legacy-routes.json").read_text())
        self.assertGreater(len(routes), 50)
        for previous, canonical in routes.items():
            self.assertTrue((ROOT/"docs"/(canonical+".md")).is_file(), canonical)
            self.assertNotEqual(previous, canonical)
        self.assertEqual(routes["guide/xgoduck-behaviors"], "xgoduck/behaviors")

    def test_xgo_configuration_has_no_microduck_import(self):
        source = (ROOT/"robots/xgoduck/scripts/run_xgoduck_baseline.py").read_text()
        self.assertIn("from xgoduck_contract import", source)
        self.assertNotIn("from policy_layout import", source)
        self.assertFalse((ROOT/"source").exists())


if __name__ == "__main__":
    unittest.main()
