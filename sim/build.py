"""CLI: 既定の設定でファームウェアをビルドするだけの入口。

使い方: python build.py [--force]
"""
import sys

from simlib import paths
from simlib.build import build_selftest, build_variant
from simlib.config import load_config, scenario_params


def main():
    force = "--force" in sys.argv[1:]
    cfg = load_config(paths.CONFIG)
    sc = cfg["scenarios"][0]
    _, overrides = scenario_params(cfg, sc)
    vid, exe = build_variant(overrides, force=force)
    print(f"variant {vid}: {exe}")
    print(f"selftest: {build_selftest(force=force)}")


if __name__ == "__main__":
    main()
