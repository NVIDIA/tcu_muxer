#!/usr/bin/env python3
"""Verify framed TX versus byte-for-byte TX, RAW writes, and RX routing."""

from __future__ import annotations

import argparse
import os
import pty
import select
import signal
import subprocess
import tempfile
import tty
from pathlib import Path

from test_physical_uart_hup import (
    RESET,
    read_exact,
    read_named_pty,
    read_until,
)


def check(binary: str, passthrough: bool, raw_enabled: bool) -> None:
    with tempfile.TemporaryDirectory(prefix="tcu-tx-tags-") as directory:
        base = Path(directory)
        config = base / "tags.conf"
        config.write_text("SOL = 0xe1\nPOSTCODE = 0xef\n")
        master, slave = pty.openpty()
        clients: dict[str, int] = {}
        process = None
        try:
            tty.setraw(slave)
            os.set_blocking(master, False)
            args = [binary, "-d", os.ttyname(slave), "-c", str(config)]
            if raw_enabled:
                args.append("-w")
            process = subprocess.Popen(
                args,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                bufsize=0,
                start_new_session=True,
            )
            for name in ("SOL", "POSTCODE", "RAW"):
                path = read_named_pty(process, name)
                clients[name] = os.open(
                    path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK
                )
                tty.setraw(clients[name])
            read_until(master, RESET, 5)
            # Alternate channels and repeat one to check every transaction.
            for name, tag in (
                ("SOL", 0xE1),
                ("POSTCODE", 0xEF),
                ("SOL", 0xE1),
            ):
                payload = b"A\xffB\x00\xfd\xffC"
                expected = payload
                if not passthrough:
                    expected = bytes((0xFF, tag)) + payload.replace(
                        b"\xff", b"\xff\xff"
                    )
                assert os.write(clients[name], payload) == len(payload)
                assert read_exact(master, len(expected), 5) == expected
                assert not select.select([master], [], [], 0.05)[0]

            # RAW input remains opt-in and is never escaped or tagged.
            payload = b"RAW\xff\xe1\x00"
            assert os.write(clients["RAW"], payload) == len(payload)
            if raw_enabled:
                assert read_exact(master, len(payload), 5) == payload
            else:
                assert not select.select([master], [], [], 0.2)[0]

            # Passthrough changes TX only; physical RX still uses normal channel tags.
            assert os.write(master, b"\xff\xe1RX_SOL") == 8
            assert read_exact(clients["SOL"], 6, 5) == b"RX_SOL"
            assert not select.select([clients["POSTCODE"]], [], [], 0.05)[0]
            process.send_signal(signal.SIGTERM)
            _, stderr = process.communicate(timeout=5)
            assert process.returncode == 0, stderr.decode(errors="replace")
        finally:
            if process is not None and process.poll() is None:
                process.kill()
                process.communicate(timeout=5)
            for fd in clients.values():
                os.close(fd)
            os.close(master)
            os.close(slave)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--passthrough", action="store_true")
    parser.add_argument("binary")
    args = parser.parse_args()
    binary = str(Path(args.binary).resolve())
    for raw_enabled in (False, True):
        check(binary, args.passthrough, raw_enabled)
    print("PASS TX framing, RAW opt-in, and RX routing")


if __name__ == "__main__":
    main()
