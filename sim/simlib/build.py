"""ファームウェアのコピーと定数の置換、g++ でのビルド。

Windows の注意（仕様 §1）: リポジトリのパスに日本語が入っているので、
g++ には cwd=sim/ からの相対パスだけを渡す。引数は応答ファイル（@file）に書く。
"""
import hashlib
import os
import re
import shutil
import subprocess
from pathlib import Path

from . import paths

GXX_CANDIDATES = [
    r"C:\Program Files (x86)\mingw64\bin\g++.exe",
    r"C:\msys64\mingw64\bin\g++.exe",
    "g++",
]

_HARNESS_FILES = [
    "Arduino.h",
    "Servo.h",
    "avr/io.h",
    "sim_api.h",
    "sim_api.cpp",
    "world.h",
    "world.cpp",
    "main.cpp",
]


class BuildError(RuntimeError):
    pass


def find_gxx():
    for c in GXX_CANDIDATES:
        if os.sep in c:
            if os.path.exists(c):
                return c
        else:
            w = shutil.which(c)
            if w:
                return w
    raise BuildError("g++ が見つからない（MinGW のパスを確認する）")


def apply_overrides(src, overrides):
    """const 宣言の中の NAME = 値 を置換する。1 か所だけに一致しなければエラー。"""
    for name, value in overrides.items():
        pat = re.compile(r"\bconst\b[^;\n]*?\b" + re.escape(name) + r"\s*=\s*([^,;\n]+)")
        matches = list(pat.finditer(src))
        if len(matches) != 1:
            raise BuildError(
                f"定数 {name} の宣言が {len(matches)} か所ある（1 か所であるべき。"
                f"ファームウェアが変わっていないか確認する）"
            )
        m = matches[0]
        src = src[: m.start(1)] + str(value) + src[m.end(1):]
    return src


def _harness_digest():
    h = hashlib.sha256()
    for name in _HARNESS_FILES:
        h.update((paths.HARNESS / name).read_bytes())
        h.update(b"\0")
    return h.hexdigest()


def sketch_headers(fw):
    """スケッチのフォルダにある .h（plan.h など）。ファームウェアが #include する"""
    return sorted(Path(fw).parent.glob("*.h"))


def variant_id(fw_source, fw=None):
    h = hashlib.sha256()
    # スケッチが違えば、中身が同じでも別のディレクトリにする（上書きを防ぐ）
    fw = Path(fw or paths.DEFAULT_FIRMWARE)
    rel = str(fw).replace("\\", "/")
    h.update(rel.encode("utf-8"))
    h.update(b"\0")
    h.update(fw_source.encode("utf-8"))
    h.update(b"\0")
    # 同じ .ino でも plan.h が変われば別のビルドにする
    for hp in sketch_headers(fw):
        h.update(hp.name.encode("utf-8"))
        h.update(b"\0")
        h.update(hp.read_bytes())
        h.update(b"\0")
    h.update(_harness_digest().encode())
    return h.hexdigest()[:12]


def _run_compile(rsp_rel, log_path):
    gxx = find_gxx()
    proc = subprocess.run(
        [gxx, "@" + rsp_rel],
        cwd=str(paths.SIM),
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
    )
    log_path.write_text((proc.stdout or "") + (proc.stderr or ""), encoding="utf-8")
    if proc.returncode != 0:
        raise BuildError(
            f"コンパイル失敗 (exit {proc.returncode})。{log_path} を見る:\n"
            + ((proc.stderr or proc.stdout or "")[-3000:])
        )


def build_variant(overrides, force=False, fw=None):
    """上書きを適用したファームウェアをビルドし、(variant, exe の絶対パス) を返す。

    fw はスケッチの絶対パス（省略時は設定の既定 = firmware/robot_main/robot_main.ino）。
    """
    fw = Path(fw) if fw is not None else paths.DEFAULT_FIRMWARE
    if not fw.exists():
        raise BuildError(f"ファームウェアが無い: {fw}")
    src = fw.read_text(encoding="utf-8")
    out_src = apply_overrides(src, overrides)
    vid = variant_id(out_src, fw)
    vdir = paths.BUILD / vid
    exe = vdir / "simrun.exe"
    if exe.exists() and not force:
        return vid, exe

    vdir.mkdir(parents=True, exist_ok=True)
    (vdir / "firmware.cpp").write_text(out_src, encoding="utf-8")
    # スケッチのフォルダの .h を、ファームウェアの隣に写す（#include "plan.h" をそのまま通す）
    for hp in sketch_headers(fw):
        shutil.copyfile(hp, vdir / hp.name)
    (vdir / "overrides.txt").write_text(
        "\n".join(f"{k}={v}" for k, v in sorted(overrides.items())) + "\n",
        encoding="utf-8",
    )
    # -D の引用符は応答ファイルの解析で落ちるので、同じ内容のヘッダを -include で渡す
    (vdir / "fw_path.h").write_text(
        f'#define FIRMWARE_SRC "build/{vid}/firmware.cpp"\n', encoding="utf-8"
    )
    rsp = vdir / "compile.rsp"
    lines = [
        "-std=gnu++17",
        "-O2",
        "-Wall",
        "-Iharness",
        "-I.",
        "-include",
        f"build/{vid}/fw_path.h",
        "harness/main.cpp",
        "harness/sim_api.cpp",
        "harness/world.cpp",
        "-o",
        f"build/{vid}/simrun.exe",
    ]
    rsp.write_text("\n".join(lines) + "\n", encoding="utf-8")
    _run_compile(f"build/{vid}/compile.rsp", vdir / "compile.log")
    if not exe.exists():
        raise BuildError(f"simrun.exe ができていない: {exe}")
    return vid, exe


def build_selftest(force=False):
    """物理・センサ・審判の単体テスト用 exe を作る。"""
    sdir = paths.BUILD / "selftest"
    exe = sdir / "selftest.exe"
    newest = max((paths.HARNESS / f).stat().st_mtime for f in
                 ["selftest.cpp", "sim_api.cpp", "world.cpp", "Arduino.h",
                  "sim_api.h", "world.h"])
    if exe.exists() and not force and exe.stat().st_mtime >= newest:
        return exe
    sdir.mkdir(parents=True, exist_ok=True)
    rsp = sdir / "compile.rsp"
    lines = [
        "-std=gnu++17",
        "-O2",
        "-Wall",
        "-Iharness",
        "harness/selftest.cpp",
        "harness/sim_api.cpp",
        "harness/world.cpp",
        "-o",
        "build/selftest/selftest.exe",
    ]
    rsp.write_text("\n".join(lines) + "\n", encoding="utf-8")
    _run_compile("build/selftest/compile.rsp", sdir / "compile.log")
    return exe
