"""Smoke checks for workspace metadata and the clock test fixture."""

from pathlib import Path
import unittest
import xml.etree.ElementTree as ET


ROOT = Path(__file__).resolve().parents[1]


class WorkspaceTest(unittest.TestCase):
    def test_planned_packages_have_matching_names(self):
        for role in ("description", "bringup", "exploration", "coordination"):
            name = f"multi_robot_{role}"
            with self.subTest(package=name):
                package = ROOT / "src" / name
                manifest = ET.parse(package / "package.xml").getroot()
                self.assertEqual(manifest.get("format"), "3")
                self.assertEqual(manifest.findtext("name"), name)
                self.assertEqual(manifest.findtext("buildtool_depend"), "ament_cmake")
                self.assertEqual(manifest.findtext("export/build_type"), "ament_cmake")
                self.assertIn(f"project({name})", (package / "CMakeLists.txt").read_text())

    def test_clock_world_matches_smoke_script(self):
        bringup = ROOT / "src/multi_robot_bringup"
        world = ET.parse(bringup / "worlds/phase0_smoke.sdf").getroot().find("world")
        self.assertIsNotNone(world)
        script = (ROOT / "scripts/smoke-phase0.sh").read_text()
        self.assertIn(f"/world/{world.get('name')}/clock@", script)
        self.assertIsNotNone(world.find("plugin[@name='gz::sim::systems::Physics']"))
        self.assertEqual(list(world.iter("include")), [])

    def test_office_geometry_is_self_contained(self):
        world_path = ROOT / "src/multi_robot_bringup/worlds/phase1_office.sdf"
        world = ET.parse(world_path).getroot().find("world")
        self.assertEqual(world.get("name"), "phase1_office")
        self.assertEqual(list(world.iter("include")), [])
        self.assertEqual(list(world.iter("uri")), [])

        models = {model.get("name"): model for model in world.findall("model")}
        self.assertTrue({"floor", "wall_north", "wall_south", "wall_east", "wall_west"} <= models.keys())
        for name, model in models.items():
            with self.subTest(model=name):
                collision_size = model.findtext("link/collision/geometry/box/size")
                visual_size = model.findtext("link/visual/geometry/box/size")
                self.assertEqual(model.findtext("static"), "true")
                self.assertIsNotNone(collision_size)
                self.assertEqual(collision_size, visual_size)
