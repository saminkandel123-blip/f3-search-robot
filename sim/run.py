"""CLI: シミュレーションを回してレポートまで作る。

使い方:
    python run.py basic                  # 理論値の 4 シナリオ（1 コマンド）
    python run.py basic --config config/two_front.yaml   # 別の車体の設定で走らせる
    python run.py basic --force          # ビルドをやり直す
    python run.py view                   # 走行の再生（ブラウザーのアニメーション）を開く
"""
import os
import subprocess
import sys
import webbrowser
from pathlib import Path

from simlib import analyze, paths, viewer
from simlib.build import build_variant
from simlib.config import load_config, scenario_params
from simlib.run import run_one


def basic(force=False, config=None):
    cfg_path = Path(config) if config else paths.CONFIG
    if not cfg_path.is_absolute():
        cfg_path = paths.SIM / cfg_path
    cfg = load_config(cfg_path)
    fw = paths.firmware_path(cfg)
    print(f"設定: {cfg_path}、ファームウェア: {fw}", flush=True)
    results = []
    for sc in cfg["scenarios"]:
        flat, overrides = scenario_params(cfg, sc)
        vid, exe = build_variant(overrides, force=force, fw=fw)
        print(f"[{sc['name']}] build {vid}", flush=True)
        summary = run_one(exe, sc["name"], flat)
        print(
            f"[{sc['name']}] judge={summary['judge_score']} "
            f"fw={summary['firmware_score']} n={summary['n_completions']} "
            f"term={summary['termination']}",
            flush=True,
        )
        results.append((sc, summary))
    report, font = analyze.generate(cfg, results)
    if font is None:
        print("警告: 日本語フォント（Yu Gothic / MS Gothic）が見つからない", flush=True)
    print(f"レポート: {report}", flush=True)
    names = [sm["name"] for _, sm in results]
    print(f"再生: {viewer.generate(names, report.parent / '再生.html')}", flush=True)
    return report


# 作った HTML は、普段使う Helium の新しいタブで開く（既定の .html の関連付けは別のブラウザー）
HELIUM = Path(os.environ.get("LOCALAPPDATA", "")) / "imput" / "Helium" / "Application" / "chrome.exe"


def view():
    out = viewer.generate()
    print(f"再生: {out}", flush=True)
    if HELIUM.exists():
        subprocess.Popen([str(HELIUM), out.as_uri()])
    else:
        webbrowser.open(out.as_uri())


def main(argv):
    cmd = argv[1] if len(argv) > 1 else "basic"
    args = argv[2:]
    force = "--force" in args
    config = None
    for i, a in enumerate(args):
        if a == "--config" and i + 1 < len(args):
            config = args[i + 1]
        elif a.startswith("--config="):
            config = a.split("=", 1)[1]
    if cmd == "basic":
        basic(force=force, config=config)
    elif cmd == "view":
        view()
    else:
        print(f"unknown command: {cmd}（basic / view）", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
