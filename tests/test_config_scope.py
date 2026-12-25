"""Offline checks for simulator config routing; no device or service required."""
import asyncio
import contextvars
import json
import os
import shutil
import threading
import uuid
import unittest
from dataclasses import replace
from pathlib import Path
from unittest.mock import patch

from handlink import arm_poses, arm_record, hanzi, pengrip, scene, tablescan, teach, trace2d
from handlink.config_scope import config_scope, current_config_root


class TestConfigScope(unittest.TestCase):
    def setUp(self):
        parent = Path(__file__).resolve().parents[1] / ".tmp"
        parent.mkdir(exist_ok=True)
        self.base = parent / ("config-scope-" + uuid.uuid4().hex)
        self.base.mkdir()
        self.addCleanup(shutil.rmtree, self.base)
        self.production = self.base / "production"
        self.production.mkdir()
        self.sim = self.base / "sim"

    def test_stateless_files_ignore_production_environment_and_explicit_paths(self):
        files = {teach.ENV_PATH: "workarea.json", pengrip.ENV_PATH: "pen.json",
                 trace2d.ENV_CONFIG: "trace.json"}
        paths = {env: str(self.production / name) for env, name in files.items()}
        production_area = teach.WorkArea(name="production", corners=(
            (100, 100, 200), (200, 100, 200), (200, 0, 200), (100, 0, 200)))
        with patch.dict(os.environ, paths):
            teach.save(production_area)
            pengrip.save(replace(pengrip.DEFAULT_GRIP, name="production"))
            trace2d.save_config({"paper_z": 100})
            originals = {path: path.read_bytes() for path in self.production.iterdir()}
            with config_scope(self.sim):
                self.assertIs(teach.load(), teach.DEFAULT)
                self.assertIs(pengrip.load(), pengrip.DEFAULT_GRIP)
                self.assertIs(trace2d.config_from_env(), trace2d.DEFAULT)
                self.assertEqual(teach.save(replace(production_area, name="sim"),
                                            self.production / "workarea.json"),
                                 self.sim / "workarea.json")
                self.assertEqual(pengrip.save(replace(pengrip.DEFAULT_GRIP, name="sim"),
                                              self.production / "pen.json"),
                                 self.sim / "pen.json")
                trace2d.save_config({"paper_z": 120}, self.production / "trace.json")
                self.assertEqual(trace2d.config_path(), self.sim / "trace.json")
                self.assertEqual(teach.load(self.production / "workarea.json").name, "sim")
                self.assertEqual(pengrip.load(self.production / "pen.json").name, "sim")
                self.assertEqual(trace2d.config_from_env(paths[trace2d.ENV_CONFIG]).paper_z, 120)
            self.assertEqual(teach.load().name, "production")
            self.assertEqual(pengrip.load().name, "production")
            self.assertEqual(trace2d.config_from_env().paper_z, 100)
            self.assertEqual({path: path.read_bytes() for path in self.production.iterdir()}, originals)
            self.assertEqual({env: os.environ[env] for env in paths}, paths)

    def test_stateful_objects_bind_their_paths_when_constructed(self):
        joints = [0] * 6
        poses_path = self.production / "arm_poses.json"
        actions_path = self.production / "arm_actions.json"
        scene_path = self.production / "scene.json"
        scan_path = self.production / "scan.json"
        bg_path = self.production / "scan_bg.png"
        with patch.dict(os.environ, {arm_poses.ENV_PATH: str(poses_path),
                                     arm_record.ENV_PATH: str(actions_path)}):
            arm_poses.PoseStore().save("production", joints)
            arm_record.ActionStore().save("production", [{"joints": joints}])
            real_scene = scene.Scene(scene_path)
            real_scene.save()
            tablescan.TableScan(real_scene, scan_path, bg_path).start()
            bg_path.write_bytes(b"production background")
            originals = {path: path.read_bytes() for path in self.production.iterdir()}
            with config_scope(self.sim):
                poses = arm_poses.PoseStore(poses_path)
                actions = arm_record.ActionStore(actions_path)
                sim_scene = scene.Scene(scene_path)
                scan = tablescan.TableScan(sim_scene, scan_path, bg_path)
                self.assertEqual(poses.state()["count"], 0)
                self.assertEqual(actions.state()["count"], 0)
                self.assertFalse(scan.enabled)
                self.assertIsNone(scan.bg)
            self.assertEqual(poses.path, self.sim / "arm_poses.json")
            self.assertEqual(actions.path, self.sim / "arm_actions.json")
            self.assertEqual(sim_scene.path, self.sim / "scene.json")
            self.assertEqual(scan.cfg_path, self.sim / "scan.json")
            self.assertEqual(scan.bg_path, self.sim / "scan_bg.png")
            poses.save("sim", joints)
            actions.save("sim", [{"joints": joints}])
            sim_scene.save()
            scan.start()
            self.assertEqual({path.name for path in self.sim.iterdir()},
                             {"arm_poses.json", "arm_actions.json", "scene.json", "scan.json"})
            self.assertEqual({path: path.read_bytes() for path in self.production.iterdir()}, originals)
            with config_scope(self.sim):
                self.assertIsNotNone(arm_poses.PoseStore().get("sim"))
                self.assertIsNotNone(arm_record.ActionStore().get("sim"))

    def test_hanzi_sim_cache_only_and_default_download_remains_available(self):
        live = self.production / "hanzi"
        live.mkdir()
        seeded = {"medians": [[[0, 0], [1, 1]]]}
        (live / "中.json").write_text(json.dumps(seeded), encoding="utf-8")
        with patch.dict(os.environ, {hanzi.ENV_DIR: str(live)}), \
                patch.object(hanzi.urllib.request, "urlopen") as network:
            with config_scope(self.sim):
                self.assertEqual(hanzi.cache_dir(), self.sim / "hanzi")
                with self.assertRaisesRegex(RuntimeError, "拟真离线模式.*中"):
                    hanzi.load_raw("中")
                self.assertFalse(self.sim.exists())
                cache = hanzi.cache_dir()
                cache.mkdir(parents=True)
                (cache / "中.json").write_text(json.dumps(seeded), encoding="utf-8")
                (cache / "坏.json").write_text("broken JSON", encoding="utf-8")
                self.assertEqual(hanzi.load_raw("中"), seeded)
                with self.assertRaisesRegex(RuntimeError, "拟真离线模式.*坏"):
                    hanzi.load_raw("坏")
                network.assert_not_called()
            response = network.return_value.__enter__.return_value
            response.read.return_value = json.dumps(seeded).encode("utf-8")
            self.assertEqual(hanzi.load_raw("中"), seeded)
            network.assert_not_called()
            self.assertEqual(hanzi.load_raw("一"), seeded)
            network.assert_called_once()
            self.assertTrue((live / "一.json").exists())

    def test_nested_exception_restores_parent_and_production_contexts(self):
        with self.assertRaisesRegex(RuntimeError, "request failure"):
            with config_scope(self.sim) as root:
                self.assertEqual(root, self.sim)
                with self.assertRaisesRegex(ValueError, "inner failure"):
                    with config_scope(self.base / "other"):
                        self.assertEqual(current_config_root(), self.base / "other")
                        raise ValueError("inner failure")
                self.assertEqual(current_config_root(), self.sim)
                raise RuntimeError("request failure")
        self.assertIsNone(current_config_root())

    def test_new_thread_needs_explicit_scope_even_with_context_copy(self):
        seen = []

        def worker():
            seen.append(current_config_root())
            with config_scope(self.base / "worker"):
                seen.append(teach.area_path())
            seen.append(current_config_root())

        with config_scope(self.sim):
            thread = threading.Thread(target=contextvars.copy_context().run, args=(worker,))
            thread.start()
            thread.join()
            self.assertEqual(teach.area_path(), self.sim / "workarea.json")
        self.assertEqual(seen, [None, self.base / "worker" / "workarea.json", None])

    def test_concurrent_async_requests_keep_distinct_roots(self):
        async def exercise():
            one_ready, two_ready = asyncio.Event(), asyncio.Event()

            async def request(root, ready, peer_ready):
                with config_scope(root):
                    ready.set()
                    await peer_ready.wait()
                    self.assertEqual(teach.area_path(), root / "workarea.json")
                self.assertIsNone(current_config_root())

            await asyncio.gather(request(self.sim, one_ready, two_ready),
                                 request(self.base / "other", two_ready, one_ready))

        asyncio.run(exercise())

    def test_linked_target_and_atomic_temp_cannot_escape_root(self):
        live = self.production / "untouched.json"
        live.write_text("{}", encoding="utf-8")
        self.sim.mkdir()
        redirected = self.sim / "trace.json"
        try:
            redirected.symlink_to(live)
        except (NotImplementedError, OSError) as exc:
            self.skipTest(f"symlinks unavailable: {exc}")
        with config_scope(self.sim), self.assertRaisesRegex(ValueError, "不能越出隔离目录"):
            trace2d.config_from_env()
        redirected.unlink()
        (self.sim / "trace.json.tmp").symlink_to(live)
        with config_scope(self.sim), self.assertRaisesRegex(ValueError, "不能越出隔离目录"):
            trace2d.save_config({"paper_z": 120})
        self.assertEqual(live.read_text(encoding="utf-8"), "{}")


if __name__ == "__main__":
    unittest.main()
