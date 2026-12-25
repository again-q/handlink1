"""Offline syntax and interaction checks for cube UI point picking."""

from pathlib import Path
import shutil
import subprocess
import unittest


ROOT = Path(__file__).resolve().parents[1]


class CubeUiKeyboardTests(unittest.TestCase):
    def test_embedded_javascript_parses_when_node_is_available(self):
        node = shutil.which("node")
        if node is None:
            self.skipTest("Node.js is not on PATH")
        source = (ROOT / "handlink" / "cubeui.py").read_text(encoding="utf-8")
        script = source.split("<script>", 1)[1].split("</script>", 1)[0]
        result = subprocess.run(
            [node, "-e", "new Function(process.argv[1]);", script],
            check=False,
            capture_output=True,
            text=True,
        )
        self.assertEqual(result.returncode, 0, result.stderr)

    def test_keyboard_equivalent_and_reversible_point_controls_exist(self):
        source = (ROOT / "handlink" / "cubeui.py").read_text(encoding="utf-8")
        self.assertIn("id=\"vision-x\"", source)
        self.assertIn("id=\"vision-y\"", source)
        self.assertIn("if (ev.key === 'Enter'){ ev.preventDefault(); confirmPoint(); }", source)
        self.assertIn("corners.pop()", source)
        self.assertIn("cancelPick('已取消点选。')", source)
        self.assertIn("已选 ' + corners.length + '/4", source)


if __name__ == "__main__":
    unittest.main()
