#!/usr/bin/env python3
"""Bench valve control for the Valve Board over an ST-Link (SWD).

Opens/closes the normally-open servo, the dump servo and the pilot solenoid
on a running board, without a radio or the ground station, and shows their
state. The board firmware must be built with VALVE_SWD_CONTROL (on by
default): it has a small RAM mailbox (g_swd_control) that this tool writes
through openocd while the board runs. The board turns each request into the
same local command an umbilical command becomes, so every firmware rule
still applies (abort, overpressure refusal, store readiness, launch
ownership); a refused command simply does not change the valve.

Nothing is halted or reset: openocd only reads and writes RAM over SWD.

  python3 tools/valve_swd_ui.py                 # window
  python3 tools/valve_swd_ui.py status          # one status read
  python3 tools/valve_swd_ui.py send dump-open  # one command, then status

Options: --elf PATH (default: newest build/*/Valve_Board26.elf), --openocd
PATH, --port N (openocd Tcl port, default 6666).
"""
from __future__ import annotations

import argparse
import glob
import os
import shutil
import socket
import subprocess
import sys
import time
from pathlib import Path
from typing import Optional

REPO = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO))
import seds_stlink  # noqa: E402  (which ST-Link is the Valve Board's)

EXPECTED_DEVICE_ID = 0x479   # STM32G491 (build.py EXPECTED_DEVICE_ID)
APP_ADDR = 0x08008200        # the application image the firmware match reads
SYMBOL = "g_swd_control"
MAGIC = 0x31435356          # "VSC1", firmware SWD_CONTROL_MAGIC
WORDS = 8                   # magic, version, request_seq, op, ack_seq, result, outputs, heartbeat
OFF_REQUEST_SEQ, OFF_OP = 8, 12

# Firmware SWD_OP_* (Core/Src/main_thread.c).
OPS = {
    "no-open": 1, "no-close": 2,
    "dump-open": 3, "dump-close": 4,
    "pilot-open": 5, "pilot-close": 6,
}
VALVES = [  # (label, outputs bit, open op, close op)
    ("Normally-open servo", 1, "no-open", "no-close"),
    ("Dump servo", 2, "dump-open", "dump-close"),
    ("Pilot solenoid", 4, "pilot-open", "pilot-close"),
]
BIT_ABORTED, BIT_READY = 8, 16
RESULTS = {0: "queued", 0x09: "queue not ready", 0x0B: "queue full", 0x1C: "busy (mutex)",
           0xE0: "unknown op", 0xF001: "refused (stale epoch)", 0xF002: "refused (commit uncertain)"}


class ToolError(Exception):
    pass


# ---------------------------------------------------------------- ELF symbol
def find_elf(explicit: Optional[str]) -> Path:
    if explicit:
        p = Path(explicit)
        if not p.is_file():
            raise ToolError(f"ELF not found: {p}")
        return p
    found = [Path(p) for p in glob.glob(str(REPO / "build" / "*" / "Valve_Board26.elf"))]
    if not found:
        raise ToolError("No build/*/Valve_Board26.elf: build the firmware first (./build.py build --release) "
                        "or pass --elf.")
    return max(found, key=lambda p: p.stat().st_mtime)


def find_tool(name: str) -> Optional[str]:
    hit = shutil.which(name)
    if hit:
        return hit
    for pattern in ("/opt/ST/*/GNU-tools-for-STM32/bin/", "/Applications/ARM/bin/", "/opt/homebrew/bin/"):
        for d in sorted(glob.glob(pattern), reverse=True):
            if os.access(d + name, os.X_OK):
                return d + name
    return None


def symbol_address(elf: Path) -> int:
    nm = find_tool("arm-none-eabi-nm")
    if not nm:
        raise ToolError("arm-none-eabi-nm not found (install the Arm GNU toolchain or STM32CubeCLT).")
    out = subprocess.run([nm, str(elf)], capture_output=True, text=True, check=True).stdout
    for line in out.splitlines():
        parts = line.split()
        if len(parts) == 3 and parts[2] == SYMBOL:
            return int(parts[0], 16)
    raise ToolError(f"{SYMBOL} is not in {elf.name}: rebuild with VALVE_SWD_CONTROL=ON (the default).")


# ---------------------------------------------------------------- openocd
class OpenOcd:
    """openocd as a child process, driven over its Tcl RPC port."""

    def __init__(self, exe: Optional[str], port: int, serial: Optional[str] = None) -> None:
        self.exe = exe or find_tool("openocd")
        if not self.exe:
            raise ToolError("openocd not found (brew install open-ocd).")
        self.port = port
        self.serial = serial
        self.proc: Optional[subprocess.Popen] = None
        self.sock: Optional[socket.socket] = None

    def start(self) -> None:
        # A serial filter only with several probes attached: OpenOCD 0.12 on
        # macOS cannot read STLINK-V3 serials, so a lone V3 must go unfiltered.
        pick = ["-c", f"adapter serial {self.serial}"] if self.serial else []
        cmd = [self.exe, "-f", "interface/stlink.cfg", *pick, "-f", "target/stm32g4x.cfg",
               "-c", "gdb_port disabled", "-c", "telnet_port disabled", "-c", f"tcl_port {self.port}"]
        # No reset or halt: init only examines the target; memory goes over the AHB-AP.
        self.proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        deadline = time.time() + 8
        while time.time() < deadline:
            if self.proc.poll() is not None:
                out = self.proc.stdout.read() if self.proc.stdout else ""
                raise ToolError("openocd could not connect to the Valve Board:\n" + _tail(out))
            try:
                self.sock = socket.create_connection(("127.0.0.1", self.port), timeout=0.5)
                self.sock.settimeout(3)
                return
            except OSError:
                time.sleep(0.2)
        self.stop()
        raise ToolError("openocd did not open its Tcl port.")

    def stop(self) -> None:
        if self.sock:
            try:
                self.sock.close()
            except OSError:
                pass
            self.sock = None
        if self.proc and self.proc.poll() is None:
            self.proc.terminate()
            try:
                self.proc.wait(3)
            except subprocess.TimeoutExpired:
                self.proc.kill()
        self.proc = None

    def cmd(self, text: str) -> str:
        if not self.sock:
            raise ToolError("not connected")
        try:
            self.sock.sendall(text.encode() + b"\x1a")
            buf = b""
            while not buf.endswith(b"\x1a"):
                chunk = self.sock.recv(4096)
                if not chunk:
                    raise OSError("closed")
                buf += chunk
        except OSError:
            raise ToolError("lost openocd:\n" + self._log())
        return buf[:-1].decode(errors="replace").strip()

    def _log(self) -> str:
        """openocd's output once it has exited (why it gave up)."""
        if self.proc is None:
            return "(no openocd)"
        try:
            self.proc.wait(3)
        except subprocess.TimeoutExpired:
            return "(openocd still running)"
        return _tail(self.proc.stdout.read() if self.proc.stdout else "")

    def read_words(self, addr: int, count: int) -> list[int]:
        out = self.cmd(f"read_memory 0x{addr:08x} 32 {count}")
        try:
            words = [int(x, 0) for x in out.split()]
        except ValueError:
            raise ToolError(f"read failed: {out}")
        if len(words) != count:
            raise ToolError(f"read failed: {out}")
        return words

    def write_word(self, addr: int, value: int) -> None:
        out = self.cmd(f"write_memory 0x{addr:08x} 32 {{0x{value:08x}}}")
        if out:
            raise ToolError(f"write failed: {out}")


def _tail(text: str, n: int = 12) -> str:
    lines = [l for l in text.splitlines() if l.strip()]
    return "\n".join(lines[-n:]) or "(no output)"


# ---------------------------------------------------------------- mailbox
class Mailbox:
    def __init__(self, ocd: OpenOcd, addr: int) -> None:
        self.ocd, self.addr = ocd, addr

    def read(self) -> dict:
        w = self.ocd.read_words(self.addr, WORDS)
        return {"magic": w[0], "version": w[1], "request_seq": w[2], "op": w[3], "ack_seq": w[4],
                "result": w[5], "outputs": w[6], "heartbeat": w[7]}

    def check(self) -> dict:
        st = self.read()
        if st["magic"] != MAGIC:
            raise ToolError(f"No SWD control mailbox at 0x{self.addr:08x} (read 0x{st['magic']:08x}). Is the "
                            "board running firmware built from this ELF, with VALVE_SWD_CONTROL?")
        return st

    def send(self, op_name: str, timeout_s: float = 1.5) -> dict:
        st = self.check()
        if st["request_seq"] != st["ack_seq"]:
            raise ToolError("the previous request is still pending (is the main thread running?)")
        seq = (st["request_seq"] + 1) & 0xFFFFFFFF
        self.ocd.write_word(self.addr + OFF_OP, OPS[op_name])
        self.ocd.write_word(self.addr + OFF_REQUEST_SEQ, seq)
        deadline = time.time() + timeout_s
        while time.time() < deadline:
            st = self.read()
            if st["ack_seq"] == seq:
                return st
            time.sleep(0.02)
        raise ToolError("the board did not take the request (main thread stalled or aborted?)")


def describe(st: dict) -> str:
    o = st["outputs"]
    valves = ", ".join(f"{name}: {'OPEN' if o & bit else 'closed'}" for name, bit, _, _ in VALVES)
    flags = []
    if o & BIT_ABORTED:
        flags.append("ABORTED")
    if not o & BIT_READY:
        flags.append("controls NOT ready")
    return valves + (f"  [{', '.join(flags)}]" if flags else "")


def result_text(code: int) -> str:
    return RESULTS.get(code, f"error 0x{code:x}")


# ---------------------------------------------------------------- window
def run_window(mb: Mailbox) -> None:
    import tkinter as tk
    from tkinter import ttk

    root = tk.Tk()
    root.title("Valve Board · SWD bench control")
    root.minsize(460, 0)
    frame = ttk.Frame(root, padding=16)
    frame.pack(fill="both", expand=True)
    ttk.Label(frame, text="Valve Board bench control (ST-Link)", font=("Helvetica", 15, "bold")).grid(
        row=0, column=0, columnspan=4, sticky="w")
    ttk.Label(frame, text="Requests go through the board's normal command checks.",
              foreground="#666").grid(row=1, column=0, columnspan=4, sticky="w", pady=(0, 10))

    state_lbls: dict[int, tk.Label] = {}
    buttons: list[ttk.Button] = []
    status = tk.StringVar(value="Connecting…")
    last = tk.StringVar(value="")

    def send(op: str) -> None:
        try:
            st = mb.send(op)
            last.set(f"{op}: {result_text(st['result'])}")
        except ToolError as e:
            last.set(f"{op}: {e}")
        poll(once=True)

    for r, (name, bit, op_open, op_close) in enumerate(VALVES, start=2):
        ttk.Label(frame, text=name, width=20).grid(row=r, column=0, sticky="w", pady=4)
        lbl = tk.Label(frame, text="—", width=8, font=("Helvetica", 12, "bold"))
        lbl.grid(row=r, column=1, padx=8)
        state_lbls[bit] = lbl
        b1 = ttk.Button(frame, text="Open", command=lambda o=op_open: send(o))
        b2 = ttk.Button(frame, text="Close", command=lambda o=op_close: send(o))
        b1.grid(row=r, column=2, padx=4)
        b2.grid(row=r, column=3, padx=4)
        buttons += [b1, b2]
    ttk.Separator(frame).grid(row=6, column=0, columnspan=4, sticky="ew", pady=10)
    ttk.Label(frame, textvariable=status).grid(row=7, column=0, columnspan=4, sticky="w")
    ttk.Label(frame, textvariable=last, foreground="#444").grid(row=8, column=0, columnspan=4, sticky="w")

    beat = {"value": None, "since": time.time()}

    def poll(once: bool = False) -> None:
        try:
            st = mb.check()
            o = st["outputs"]
            for bit, lbl in state_lbls.items():
                lbl.config(text="OPEN" if o & bit else "closed", fg="#1a7f37" if o & bit else "#555")
            if st["heartbeat"] != beat["value"]:
                beat["value"], beat["since"] = st["heartbeat"], time.time()
            alive = time.time() - beat["since"] < 1.0
            flags = []
            if o & BIT_ABORTED:
                flags.append("ABORTED: valve commands are ignored")
            if not o & BIT_READY:
                flags.append("controls not ready (persistent store)")
            status.set(("Board running" if alive else "Board NOT running (heartbeat stopped)")
                       + (" · " + " · ".join(flags) if flags else ""))
            for b in buttons:
                b.state(["!disabled"] if alive else ["disabled"])
        except ToolError as e:
            status.set(f"Error: {e}")
            for b in buttons:
                b.state(["disabled"])
        if not once:
            root.after(200, poll)

    poll()
    root.mainloop()


# ---------------------------------------------------------------- ST-Link
def pick_stlink(explicit: Optional[str], elf: Path) -> Optional[str]:
    """The Valve Board's ST-Link when several are attached (its MCU, then its
    firmware: the build's .bin next to the ELF); not detected: a warning and
    a numbered choice. None: a single probe (no filter needed)."""
    image = elf.with_suffix(".bin")
    say = lambda kind, msg: print(("warning: " if kind == "warn" else "") + msg)  # noqa: E731
    try:
        probes = seds_stlink.list_probes(seds_stlink.find_cli()) if seds_stlink.find_cli() and not explicit else []
        if not explicit and len(probes) <= 1:
            serial = None
            det = seds_stlink.detect(seds_stlink.find_cli(), EXPECTED_DEVICE_ID, None, APP_ADDR, "the Valve Board")
            if det.warning and det.probes:
                say("warn", det.warning + "; the mailbox check below refuses any other board")
            return serial
        return seds_stlink.choose(seds_stlink.find_cli(), EXPECTED_DEVICE_ID, image if image.exists() else None,
                                  APP_ADDR, explicit=explicit, say=say, board="the Valve Board")
    except seds_stlink.StlinkError as e:
        raise ToolError(str(e))


# ---------------------------------------------------------------- main
def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("action", nargs="?", choices=["ui", "status", "send"], default="ui")
    ap.add_argument("op", nargs="?", choices=sorted(OPS), help="with send")
    ap.add_argument("--elf")
    ap.add_argument("--openocd")
    ap.add_argument("--port", type=int, default=6666)
    ap.add_argument("--serial", help="ST-Link serial (default: detect the Valve Board; env SEDS_STLINK_SERIAL)")
    args = ap.parse_args()
    if args.action == "send" and not args.op:
        ap.error("send needs an op: " + ", ".join(sorted(OPS)))
    ocd = None
    try:
        elf = find_elf(args.elf)
        addr = symbol_address(elf)
        print(f"{elf.relative_to(REPO) if elf.is_relative_to(REPO) else elf}: {SYMBOL} at 0x{addr:08x}")
        serial = pick_stlink(args.serial, elf)
        ocd = OpenOcd(args.openocd, args.port, serial)
        ocd.start()
        mb = Mailbox(ocd, addr)
        if args.action == "ui":
            mb.check()
            run_window(mb)
        elif args.action == "status":
            print(describe(mb.check()))
        else:
            st = mb.send(args.op)
            print(f"{args.op}: {result_text(st['result'])}")
            time.sleep(0.3)
            print(describe(mb.check()))
        return 0
    except ToolError as e:
        print(f"error: {e}", file=sys.stderr)
        return 1
    finally:
        if ocd:
            ocd.stop()


if __name__ == "__main__":
    sys.exit(main())
