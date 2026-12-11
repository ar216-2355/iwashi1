#!/usr/bin/env python3
"""
エンコーダーのカウントをST-Link経由でPCにリアルタイム表示するモニター。

マイコンを停止させずに(OpenOCDのメモリ読み出しで) Encoder.c の
s_total_count / s_speed_cps と TIM3->CNT を周期的に読み出して表示する。
変数のアドレスはビルド済みELFから自動で取得するので、再ビルドしても追従する。

使い方:
    python3 tools/encoder_monitor.py            # 20Hzで表示
    python3 tools/encoder_monitor.py --hz 50    # 更新頻度を変更
  実行中のキー操作: Enterで基準(相対カウント)を0にリセット / Ctrl+Cで終了

注意:
  - CubeIDEでデバッグ中だとST-Linkを取り合うので、デバッグを止めてから使うこと。
  - 書き込まれているファームと --elf のELFが一致している必要がある。
"""
import argparse
import glob
import os
import select
import socket
import subprocess
import sys
import time

PROJECT_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DEFAULT_ELF = os.path.join(PROJECT_DIR, "STM32CubeIDE", "Debug", "iwashi1.elf")
CUBEIDE_PLUGINS = "/Applications/STM32CubeIDE.app/Contents/Eclipse/plugins"

TIM3_CNT_ADDR = 0x40000424
TCL_PORT = 6666
TCL_TERMINATOR = b"\x1a"


def find_one(pattern):
    hits = sorted(glob.glob(pattern))
    if not hits:
        sys.exit(f"見つかりません: {pattern}")
    return hits[-1]


def find_symbols(elf_path, names, optional=()):
    nm = find_one(os.path.join(CUBEIDE_PLUGINS, "*gnu-tools-for-stm32*", "tools", "bin", "arm-none-eabi-nm"))
    out = subprocess.run([nm, elf_path], capture_output=True, text=True, check=True).stdout
    addrs = {}
    for line in out.splitlines():
        parts = line.split()
        if len(parts) == 3 and (parts[2] in names or parts[2] in optional):
            addrs[parts[2]] = int(parts[0], 16)
    missing = [n for n in names if n not in addrs]
    if missing:
        sys.exit(f"ELFにシンボルがありません: {missing}")
    return addrs


class OpenOcd:
    def __init__(self):
        openocd = find_one(os.path.join(CUBEIDE_PLUGINS, "*externaltools.openocd.macos64_*", "tools", "bin", "openocd"))
        scripts = find_one(os.path.join(CUBEIDE_PLUGINS, "*debug.openocd_*", "resources", "openocd", "st_scripts"))
        self.proc = subprocess.Popen(
            [openocd, "-s", scripts,
             "-f", "interface/stlink-dap.cfg", "-c", "transport select dapdirect_swd",
             "-f", "target/stm32g4x.cfg",
             "-c", f"tcl_port {TCL_PORT}", "-c", "gdb_port disabled", "-c", "telnet_port disabled",
             "-c", "init"],  # resetもhaltもしない(ファームは動いたまま)
            stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
        self.sock = None
        deadline = time.time() + 10
        while time.time() < deadline:
            if self.proc.poll() is not None:
                sys.exit("OpenOCDの起動に失敗しました:\n" + self.proc.stderr.read().decode(errors="replace"))
            try:
                self.sock = socket.create_connection(("127.0.0.1", TCL_PORT), timeout=2)
                break
            except OSError:
                time.sleep(0.2)
        if self.sock is None:
            self.close()
            sys.exit("OpenOCDに接続できませんでした(ST-Linkの接続を確認してください)")

    def cmd(self, command):
        self.sock.sendall(command.encode() + TCL_TERMINATOR)
        buf = b""
        while not buf.endswith(TCL_TERMINATOR):
            chunk = self.sock.recv(4096)
            if not chunk:
                raise ConnectionError("OpenOCDとの接続が切れました")
            buf += chunk
        return buf[:-1].decode(errors="replace").strip()

    def read_u32(self, addr):
        return int(self.cmd(f"read_memory 0x{addr:08x} 32 1"), 0)

    def close(self):
        if self.sock:
            try:
                self.cmd("shutdown")
            except Exception:
                pass
            self.sock.close()
        if self.proc.poll() is None:
            self.proc.terminate()
            self.proc.wait(timeout=5)


def to_s32(v):
    return v - (1 << 32) if v & 0x80000000 else v


def main():
    ap = argparse.ArgumentParser(description="エンコーダーカウントのリアルタイム表示")
    ap.add_argument("--elf", default=DEFAULT_ELF, help="書き込み済みファームのELF")
    ap.add_argument("--hz", type=float, default=20.0, help="更新頻度[Hz]")
    args = ap.parse_args()

    # s_measured_rpm_x10はBLDC速度制御(BldcMotor.c)の実測回転数。無いファームでは表示しない
    syms = find_symbols(args.elf, ["s_total_count", "s_speed_cps"], optional=["s_measured_rpm_x10"])
    show_rpm = "s_measured_rpm_x10" in syms
    ocd = OpenOcd()
    print("エンコーダーモニター開始  (Enter: 相対カウントを0に / Ctrl+C: 終了)\n")
    rpm_header = f" {'モータrpm':>9}" if show_rpm else ""
    print(f"{'累積カウント':>12} {'相対':>8} {'速度[cps]':>10} {'TIM3 CNT':>9}{rpm_header}  方向")

    interval = 1.0 / args.hz
    base = None
    last_total = None
    direction = "  停止"
    watch_stdin = sys.stdin.isatty()
    try:
        while True:
            total = to_s32(ocd.read_u32(syms["s_total_count"]))
            speed = to_s32(ocd.read_u32(syms["s_speed_cps"]))
            cnt = ocd.read_u32(TIM3_CNT_ADDR) & 0xFFFF
            if base is None:
                base = total
            if last_total is not None and total != last_total:
                direction = "→ 正転(+)" if total > last_total else "← 逆転(-)"
            elif speed == 0:
                direction = "  停止"
            last_total = total

            rpm_text = f" {to_s32(ocd.read_u32(syms['s_measured_rpm_x10'])) / 10:>9.1f}" if show_rpm else ""
            sys.stdout.write(f"\r{total:>12d} {total - base:>+8d} {speed:>+10d} {cnt:>9d}{rpm_text}  {direction}   ")
            sys.stdout.flush()

            if not watch_stdin:
                time.sleep(interval)
            elif select.select([sys.stdin], [], [], interval)[0]:
                sys.stdin.readline()
                base = total
                sys.stdout.write("\x1b[1A")  # Enterで進んだ行を戻す
    except KeyboardInterrupt:
        print("\n終了します")
    finally:
        ocd.close()


if __name__ == "__main__":
    main()
