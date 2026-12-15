"""1 シナリオの実行。"""
import json
import subprocess

from . import paths


class RunError(RuntimeError):
    pass


def write_params(flat, path):
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", encoding="utf-8", newline="\n") as f:
        for k in sorted(flat):
            f.write(f"{k}={flat[k]}\n")


def run_one(exe, name, flat):
    """exe を runs/<name>/ で 1 回走らせ、summary を返す。"""
    run_dir = paths.RUNS / name
    run_dir.mkdir(parents=True, exist_ok=True)
    params = run_dir / "params.txt"
    write_params(flat, params)
    # 日本語の絶対パスを C++ に渡さない（fopen の文字コード問題を避ける）
    proc = subprocess.run(
        [str(exe), f"runs/{name}", f"runs/{name}/params.txt"],
        cwd=str(paths.SIM),
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
    )
    (run_dir / "run.log").write_text(
        (proc.stdout or "") + (proc.stderr or ""), encoding="utf-8"
    )
    if proc.returncode != 0:
        raise RunError(
            f"実行が失敗した ({name}, exit {proc.returncode}):\n"
            + ((proc.stderr or proc.stdout or "")[-2000:])
        )
    summary_path = run_dir / "summary.json"
    if not summary_path.exists():
        raise RunError(f"summary.json が無い: {summary_path}")
    with open(summary_path, encoding="utf-8") as f:
        summary = json.load(f)
    summary["name"] = name
    return summary
