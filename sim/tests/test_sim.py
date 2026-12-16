"""単体テスト（python -m unittest discover -s tests、cwd=sim/）。

物理・センサ・審判は harness/selftest.cpp の exe を呼んで確かめる。
"""
import json
import subprocess
import sys
import unittest

from simlib import paths
from simlib.build import BuildError, apply_overrides, build_selftest, variant_id
from simlib.config import load_config, scenario_params
from simlib.run import write_params

PARAMS_REL = "build/selftest/params.txt"
TWO_FRONT = paths.SIM / "config" / "two_front.yaml"
TWO_FRONT_SKETCH = paths.REPO / "firmware" / "robot_two_front" / "robot_two_front.ino"


def _write_params(config=None):
    cfg = load_config(config or paths.CONFIG)
    flat, _ = scenario_params(cfg, cfg["scenarios"][0])
    write_params(flat, paths.BUILD / "selftest" / "params.txt")


def run_selftest(name, config=None):
    exe = build_selftest()
    _write_params(config)
    proc = subprocess.run(
        [str(exe), name, PARAMS_REL],
        cwd=str(paths.SIM),
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
    )
    if proc.returncode != 0:
        raise AssertionError(f"selftest {name} が失敗: {proc.stderr}\n{proc.stdout}")
    line = [l for l in proc.stdout.splitlines() if l.strip().startswith("{")][-1]
    return json.loads(line)


class BuildOverrideTest(unittest.TestCase):
    def test_multi_declaration_line(self):
        src = paths.FIRMWARE.read_text(encoding="utf-8")
        out = apply_overrides(src, {"START_Y": "77"})
        self.assertIn("START_Y = 77", out)
        # 【2026.12.16 Rev.0.7】START_X は実測の 85.3（白い面 170.5×80 の中央）。指定した START_Y 以外は変えない
        self.assertIn("START_X = 85.3", out)   # 同じ行の他は変えない
        self.assertIn("START_H = 90", out)

    def test_bool_and_mode(self):
        src = paths.FIRMWARE.read_text(encoding="utf-8")
        out = apply_overrides(src, {"ENABLE_REAR_GRAB": "true", "MODE": "MODE_RUN"})
        self.assertIn("const bool ENABLE_REAR_GRAB = true;", out)
        self.assertIn("const uint8_t MODE = MODE_RUN;", out)

    def test_unknown_name_raises(self):
        src = paths.FIRMWARE.read_text(encoding="utf-8")
        with self.assertRaises(BuildError):
            apply_overrides(src, {"NO_SUCH_CONST": "1"})

    def test_ambiguous_name_raises(self):
        src = "const int A = 1;\nconst int A = 2;\n"
        with self.assertRaises(BuildError):
            apply_overrides(src, {"A": "3"})


class FirmwareSelectionTest(unittest.TestCase):
    def test_firmware_from_config(self):
        cfg = load_config(TWO_FRONT)
        self.assertEqual(paths.firmware_path(cfg).name, "robot_two_front.ino")

    def test_python_only_keys_removed(self):
        cfg = load_config(TWO_FRONT)
        flat, _ = scenario_params(cfg, cfg["scenarios"][0])
        self.assertNotIn("firmware", flat)          # C++ は知らないキーをエラーにする
        self.assertNotIn("output.strategy", flat)
        self.assertNotIn("scenarios", flat)

    def test_variant_id_differs_by_sketch(self):
        # 中身が同じでも、スケッチが違えばビルドのディレクトリを分ける
        self.assertNotEqual(
            variant_id("same", paths.FIRMWARE),
            variant_id("same", paths.SIM / "firmware_other.ino"),
        )

    def test_overrides_apply_to_two_front_sketch(self):
        if not TWO_FRONT_SKETCH.exists():
            self.skipTest(f"2 個方式のスケッチがまだ無い: {TWO_FRONT_SKETCH}")
        src = TWO_FRONT_SKETCH.read_text(encoding="utf-8")
        out = apply_overrides(src, {"KP_STEER": "4", "STEER_MAX": "20"})
        self.assertIn("KP_STEER = 4", out)
        self.assertIn("STEER_MAX = 20", out)


class TwoFrontSensorTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        build_selftest()

    def test_sensor_boxes(self):
        r = run_selftest("box", TWO_FRONT)
        # 車体の板（幅 9.2cm）からは外、距離センサの箱（左右 ∓4cm、幅 4.5cm、内側 5°）の内側
        self.assertEqual(r["d_in_left"], 0.0)
        self.assertEqual(r["d_in_right"], 0.0)
        # 箱の外側 1cm の点は、箱の縁から約 1cm（箱が無ければ板から 2.65cm）
        self.assertAlmostEqual(r["d_out_left"], 0.99, delta=0.03)

    def test_inward_sensors_and_one_pin(self):
        r = run_selftest("two_front", TWO_FRONT)
        # 正面 8cm（センサの並ぶ線から）の缶。FL(前9,右-4)・FR(前9,右+4) のどちらからも
        # 中心まで sqrt(8^2+4^2)=8.94cm、面まで 5.69cm（半径 3.25 を引く）
        self.assertAlmostEqual(r["d_FL"], 5.69, delta=0.1)
        self.assertAlmostEqual(r["d_FR"], 5.69, delta=0.1)
        # FR は D10 の 1 本兼用ピン（出力→入力に切り替えたあとの pulseIn）でも測れる
        self.assertGreater(r["w_FR"], 0)
        self.assertAlmostEqual(r["w_FR"] / 58.5, r["d_FR"], delta=0.02)
        # 40cm 先・右へ 18cm。FL は内側へ 5° 向いているので見える
        # （向き 0° なら |28.8°|-4.1°=24.7° でビーム ±20° の外）
        self.assertAlmostEqual(r["d_FL_far"], 42.40, delta=0.2)


class PhysicsTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        build_selftest()

    def test_straight(self):
        r = run_selftest("straight")
        # firmware 表: PWM 200 → 32cm/s、時定数 40ms
        self.assertAlmostEqual(r["v_cm_s"], 32.0, delta=0.3)
        self.assertGreater(r["dist_cm"], 90.0)
        self.assertLess(r["dist_cm"], 99.0)

    def test_turn(self):
        r = run_selftest("turn")
        # 2×v/track = 2×24/9.45 rad/s = 291.0°/s（時計回り）。トレッドは【実測 12-16】
        self.assertGreater(r["dh_deg"], 0.0)
        self.assertAlmostEqual(r["omega_now_deg_s"], 291.03, delta=2.0)
        self.assertAlmostEqual(r["omega_pred_deg_s"], 291.03, delta=2.0)

    def test_sonar_geometry(self):
        r = run_selftest("sonar")
        self.assertAlmostEqual(r["surface"], 56.75, places=2)
        self.assertAlmostEqual(r["d_0"], 56.75, delta=0.1)
        # ビーム ±20°: 缶の角半径は asin(3.25/60)=3.1° なので 20° は見え、26° は見えない
        self.assertAlmostEqual(r["d_20"], 56.75, delta=0.2)
        self.assertEqual(r["d_26"], 0.0)

    def test_photo(self):
        r = run_selftest("photo")
        self.assertEqual(r["pf1_in_circle"], 1)
        self.assertEqual(r["pf2_in_circle"], 1)
        self.assertEqual(r["pb1_center"], 0)
        self.assertEqual(r["pf1_outside"], 1)

    def test_judge_hold(self):
        r = run_selftest("judge")
        self.assertEqual(r["n_1_9s"], 0)
        self.assertEqual(r["n_2_1s"], 1)
        self.assertEqual(r["score"], 10)
        self.assertEqual(r["no_counts"], 0)

    def test_judge_short_is_no_count(self):
        r = run_selftest("judge_short")
        self.assertEqual(r["n"], 0)
        self.assertEqual(r["score"], 0)
        self.assertEqual(r["no_counts"], 1)


if __name__ == "__main__":
    unittest.main()
