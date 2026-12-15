"""シミュレーターの置き場所。"""
from pathlib import Path

SIM = Path(__file__).resolve().parents[1]
REPO = SIM.parent
HARNESS = SIM / "harness"
BUILD = SIM / "build"
RUNS = SIM / "runs"
STRATEGIES = REPO / "作戦"  # 結果は 作戦/<作戦名>/結果/<日付>_<内容>/ に置く
CONFIG = SIM / "config" / "default.yaml"

# 設定に firmware: が無いときの既定（01 の車体）
DEFAULT_FIRMWARE = REPO / "firmware" / "robot_main" / "robot_main.ino"
FIRMWARE = DEFAULT_FIRMWARE


def firmware_path(cfg):
    """設定の firmware: （リポジトリからの相対パス）を絶対パスにする。"""
    rel = (cfg or {}).get("firmware")
    if not rel:
        return DEFAULT_FIRMWARE
    return (REPO / rel).resolve()
