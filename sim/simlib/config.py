"""設定 yaml の読み込み・継承・平坦化。"""
import copy
from pathlib import Path

import yaml


def load_config(path):
    path = Path(path)
    with open(path, encoding="utf-8") as f:
        cfg = yaml.safe_load(f) or {}
    base_name = cfg.pop("extends", None)
    if base_name:
        base = load_config((path.parent / base_name).resolve())
        cfg = deep_merge(base, cfg)
    return cfg


def deep_merge(a, b):
    out = copy.deepcopy(a)
    for k, v in b.items():
        if isinstance(v, dict) and isinstance(out.get(k), dict):
            out[k] = deep_merge(out[k], v)
        else:
            out[k] = copy.deepcopy(v)
    return out


def _fmt(v):
    if isinstance(v, bool):
        return "true" if v else "false"
    if isinstance(v, float):
        return repr(v)
    return str(v)


def _fmt_list(v):
    if v and isinstance(v[0], (list, tuple)):
        return ",".join(f"{_fmt(a)}:{_fmt(b)}" for a, b in v)
    return ",".join(_fmt(x) for x in v)


def flatten(cfg):
    out = {}

    def walk(prefix, node):
        for k, v in node.items():
            key = f"{prefix}.{k}" if prefix else k
            if isinstance(v, dict):
                walk(key, v)
            elif isinstance(v, list) and v and isinstance(v[0], dict):
                # dict の並び（距離センサなど）は 1 個ずつ key.0.name の形にする
                for i, item in enumerate(v):
                    walk(f"{key}.{i}", item)
            elif isinstance(v, list):
                out[key] = _fmt_list(v)
            else:
                out[key] = _fmt(v)

    walk("", cfg)
    return out


def scenario_params(cfg, scenario):
    """1 シナリオ分の平坦な params とファームウェアの上書きを返す。

    scenario には次を書ける（省略可）:
      speed_table: firmware / theory
      rear_grab: true / false
      config: {…}      そのシナリオだけ設定を上書きする（ビーム幅・no_echo_hold_ms など）
      overrides: {…}   そのシナリオだけファームウェアの定数を上書きする（KP_STEER など）
    """
    c = copy.deepcopy(cfg)
    c.pop("scenarios", None)
    c.pop("output", None)
    c.pop("firmware", None)   # Python 側だけで使う（build.py が読む）
    c = deep_merge(c, scenario.get("config") or {})
    overrides = dict(c.pop("firmware_overrides", {}) or {})
    overrides.update(scenario.get("overrides") or {})
    tables = c["physics"].pop("tables")
    table_name = scenario.get("speed_table", c["physics"].get("speed_table", "firmware"))
    if table_name not in tables:
        raise KeyError(f"speed_table '{table_name}' が tables に無い")
    c["physics"]["speed_points"] = tables[table_name]
    c["physics"].pop("speed_table", None)
    if "rear_grab" in scenario:
        overrides["ENABLE_REAR_GRAB"] = "true" if scenario["rear_grab"] else "false"
    # yaml の true/false を C++ の true/false にする
    overrides = {
        k: ("true" if v is True else "false" if v is False else v)
        for k, v in overrides.items()
    }
    return flatten(c), overrides
