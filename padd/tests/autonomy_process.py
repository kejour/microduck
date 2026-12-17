#!/usr/bin/env python3
"""The actual padd-feetech process sharing the robot with the duck on its own (autod).

Official 0.23.2 `padd`'s handoff (docs/design/autonomous.md §3), checked on the real binary with a
fake robotd and the UDP pad (`[netpad]`), so no input device is read:

1. it names itself `padd` in `hello` before anything else;
2. with `robot.mode` saying `autonomous`, a connected pad with centred sticks sends nothing;
3. a stick engages it at once; `[autonomous] pad_idle_s` after the last touch it sends one zero
   twist and a closed beak, then nothing again;
4. with the switch off (heard within a second) the connected pad heartbeats as it always has.

Usage: python3 autonomy_process.py --binary target/debug/padd-feetech
"""
import argparse
import glob
import json
from pathlib import Path
import socket
import struct
import subprocess
import tempfile
import threading
import time

IDLE_S = 1.0


def free_udp_port():
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def datagram(seq, ly=0):
    """One 28-byte DKPD v1 pad state: lx ly rx ry lt rt, then the buttons."""
    b = bytearray(28)
    b[0:4] = b"DKPD"
    b[4] = 1
    b[6:10] = struct.pack("<I", seq)
    b[10:14] = struct.pack("<I", seq * 20)
    b[14:26] = struct.pack("<6h", 0, ly, 0, 0, 0, 0)
    return bytes(b)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--binary", type=Path, required=True)
    args = parser.parse_args()
    assert not glob.glob("/dev/input/event*"), "Use a Linux environment without input devices"
    with tempfile.TemporaryDirectory(prefix="padd-autonomy-") as name:
        directory = Path(name)
        robot = directory / "robot.sock"
        listener = socket.socket(socket.AF_UNIX)
        listener.bind(str(robot))
        listener.listen()
        listener.settimeout(0.1)
        stop = threading.Event()
        autonomous = {"on": True}
        lock = threading.Lock()
        # (time, connection, method, params) for every line padd sends.
        lines = []
        hellos = {}
        failures = []
        counter = [0]

        def connection(peer, conn):
            try:
                with peer, peer.makefile("rwb") as stream:
                    for line in stream:
                        request = json.loads(line)
                        method = request.get("method")
                        with lock:
                            lines.append((time.monotonic(), conn, method, request.get("params")))
                        if method == "hello":
                            hellos[conn] = (request["params"] or {}).get("client")
                        if "id" not in request:
                            continue
                        if method == "robot.mode":
                            result = {"mode": "walk", "autonomous": autonomous["on"]}
                        elif method == "hello":
                            result = {"api_version": request["params"]["api_version"]}
                        else:
                            result = {"accepted": True}
                        stream.write((json.dumps({"jsonrpc": "2.0", "id": request["id"], "result": result}) + "\n").encode())
                        stream.flush()
            except (BrokenPipeError, ConnectionResetError):
                pass
            except BaseException as error:
                failures.append(repr(error))

        def accept():
            while not stop.is_set():
                try:
                    peer, _ = listener.accept()
                except socket.timeout:
                    continue
                counter[0] += 1
                threading.Thread(target=connection, args=(peer, counter[0]), daemon=True).start()

        thread = threading.Thread(target=accept, daemon=True)
        thread.start()
        port = free_udp_port()
        config = directory / "robotd.toml"
        config.write_text(
            '[bus]\nprotocol = "feetech"\n'
            f'[netpad]\nenabled = true\nport = {port}\ntimeout_ms = 250\n'
            f'[autonomous]\npad_idle_s = {IDLE_S}\n'
        )
        pad = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        seq = [0]

        def send_for(seconds, ly=0):
            until = time.monotonic() + seconds
            while time.monotonic() < until:
                seq[0] += 1
                pad.sendto(datagram(seq[0], ly), ("127.0.0.1", port))
                time.sleep(0.02)

        def driving_calls(conn, since, until=None):
            with lock:
                return [(t, m, p) for (t, c, m, p) in lines
                        if c == conn and t >= since and (until is None or t < until)
                        and m in {"robot.move", "robot.mouth", "robot.head", "robot.pose", "robot.sound"}]

        with (directory / "stderr.log").open("wb") as errors:
            process = subprocess.Popen(
                [str(args.binary), "--socket", str(robot), "--config", str(config),
                 "--tap-socket", str(directory / "pad.sock"),
                 "--mapping-socket", str(directory / "mapping.sock"),
                 "--mapping-state-dir", str(directory / "profiles")],
                stdout=subprocess.DEVNULL, stderr=errors)
            try:
                deadline = time.monotonic() + 5
                while not any(v == "padd" for v in hellos.values()):
                    assert process.poll() is None, (directory / "stderr.log").read_text()
                    assert time.monotonic() < deadline, "no hello from padd"
                    time.sleep(0.01)
                main_conn = next(c for c, v in hellos.items() if v == "padd")
                with lock:
                    first = next(m for (_, c, m, _) in lines if c == main_conn)
                assert first == "hello", f"hello must come first, got {first}"

                # 2. Autonomy on, a connected pad with centred sticks: nothing at all.
                t0 = time.monotonic()
                send_for(1.5)
                quiet = driving_calls(main_conn, t0)
                assert quiet == [], f"an untouched pad spoke while the duck is on its own: {quiet[:5]}"

                # 3. A stick engages it in its own tick.
                t1 = time.monotonic()
                send_for(0.4, ly=20000)
                moves = [p for (_, m, p) in driving_calls(main_conn, t1) if m == "robot.move"]
                assert any(abs(p.get("vx", 0.0)) > 0.05 for p in moves), f"a touched pad did not drive: {moves[:5]}"

                # ... and lets go once, pad_idle_s after the last touch.
                t2 = time.monotonic()
                send_for(IDLE_S + 0.8)
                end = time.monotonic()
                after = driving_calls(main_conn, t2)
                assert len(after) >= 2, f"nothing between the touch and the let-go: {after}"
                # The let-go is the last thing said: a zero twist, then a closed beak.
                (_, m1, p1), (letgo_at, m2, p2) = after[-2], after[-1]
                assert m1 == "robot.move" and not any((p1 or {}).get(k, 0.0) for k in ("vx", "vy", "vyaw")), after[-3:]
                assert m2 == "robot.mouth" and (p2 or {}).get("open") == 0.0, after[-3:]
                waited = letgo_at - t2
                assert IDLE_S - 0.15 <= waited <= IDLE_S + 0.4, f"let go after {waited:.2f}s, idle is {IDLE_S}s"
                assert end - letgo_at >= 0.3, "not enough silence observed after the let-go"

                # 4. Switched off: the same centred pad drives (heartbeats) again within a second or so.
                autonomous["on"] = False
                t3 = time.monotonic()
                send_for(1.8)
                back = [m for (_, m, _) in driving_calls(main_conn, t3) if m == "robot.move"]
                assert back, "with the duck on its own off the connected pad must drive as before"

                assert process.poll() is None, (directory / "stderr.log").read_text()
                assert not failures, failures
                print(json.dumps({"ok": True, "hello_client": "padd", "untouched_quiet_s": 1.5,
                                  "let_go_after_s": round(letgo_at - t2, 2),
                                  "moves_after_switch_off": len(back)}, sort_keys=True))
            finally:
                process.terminate()
                process.wait(timeout=3)
                stop.set()
                thread.join(timeout=1)
                listener.close()
                pad.close()


if __name__ == "__main__":
    main()
