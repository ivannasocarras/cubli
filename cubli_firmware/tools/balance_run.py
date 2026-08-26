"""Run one closed-loop balance attempt and capture the whole thing.

    python tools/balance_run.py [COM4] [out.log]

What it does, in order:
  1. resets the board over DTR/RTS  (this also clears a sticky FAULT)
  2. waits for you to stand the cube on its balance edge and hold it steady
  3. sends MODE=BALANCE over the WebSocket the instant it sees a steady cube
  4. captures 12 s of console and writes it to a log

Timestamps in the log are relative to the moment the command was sent, so
t=0 is the engage point.

The cube must be on WiFi - the firmware prints its address at boot:
    WIFI_MANAGER: Connected to "..." - reachable at ws://10.0.0.98/ws
Set CUBE_HOST below if it changes (DHCP will move it eventually).
"""

import base64
import os
import re
import socket
import sys
import threading
import time

import serial

CUBE_HOST = "10.0.0.98"
PORT = int(os.environ.get("CUBE_WS_PORT", "80"))

# Send the command once |theta| has been under this for ENGAGE_HITS checks.
# This is only a coarse "is the cube roughly placed" test. The firmware has a
# much tighter gate of its own - BALANCE_CAPTURE_RAD, currently 0.57 deg, held
# for 200 ms - and it is that gate, not this one, that decides when the loop
# actually arms. So KEEP HOLDING after the send; wait for the ENGAGED cue.
ENGAGE_DEG = 2.5
ENGAGE_HITS = 6
CAPTURE_S = 12.0
WAIT_TIMEOUT_S = 90.0


def ws_send(host, port, message):
    """Minimal RFC6455 client: handshake, one masked text frame, close."""
    key = base64.b64encode(os.urandom(16)).decode()
    sock = socket.create_connection((host, port), timeout=5)
    sock.sendall(
        (
            "GET /ws HTTP/1.1\r\n"
            f"Host: {host}\r\n"
            "Upgrade: websocket\r\n"
            "Connection: Upgrade\r\n"
            f"Sec-WebSocket-Key: {key}\r\n"
            "Sec-WebSocket-Version: 13\r\n\r\n"
        ).encode()
    )
    buf = b""
    while b"\r\n\r\n" not in buf:
        chunk = sock.recv(1024)
        if not chunk:
            raise RuntimeError("server closed during handshake")
        buf += chunk
    if b"101" not in buf.split(b"\r\n")[0]:
        raise RuntimeError("handshake refused: " + buf.split(b"\r\n")[0].decode())

    payload = message.encode()
    mask = os.urandom(4)
    frame = bytes([0x81, 0x80 | len(payload)]) + mask
    frame += bytes(b ^ mask[i % 4] for i, b in enumerate(payload))
    sock.sendall(frame)
    return sock


def main():
    port_name = sys.argv[1] if len(sys.argv) > 1 else "COM4"
    # Default to a timestamped name. Reusing one filename silently destroys the
    # previous run, and comparing runs is the whole point - the bias estimate
    # is only trustworthy as a median over two or three.
    out_path = (sys.argv[2] if len(sys.argv) > 2
                else time.strftime("balance_run_%Y%m%d_%H%M%S.log"))

    lines = []
    stop = threading.Event()

    def reader():
        ser = serial.Serial(port_name, 115200, timeout=0.3)
        # Pulse RTS to reset. On the CH343 this drives EN; DTR must stay
        # deasserted or the chip enters the bootloader instead of running.
        ser.setDTR(False)
        ser.setRTS(True)
        time.sleep(0.1)
        ser.setRTS(False)
        ser.reset_input_buffer()
        while not stop.is_set():
            raw = ser.readline()
            if raw:
                lines.append((time.time(), raw.decode("utf-8", "replace").rstrip()))
        ser.close()

    thread = threading.Thread(target=reader, daemon=True)
    thread.start()

    # Wait out the Madgwick acquisition first. The quaternion seeds to identity
    # and needs MADGWICK_ACQUIRE_MS at the high gain to find the real attitude;
    # until it announces itself, theta is meaningless and could stray through
    # the engage window by accident.
    print(f"reset {port_name}. Waiting for the orientation filter to acquire...")
    acq_deadline = time.time() + 25
    while time.time() < acq_deadline:
        if any("Orientation acquired" in text for _, text in lines):
            break
        time.sleep(0.2)
    else:
        print("    (no acquire message - continuing anyway)")

    print("Stand the cube on its balance edge and hold it steady.")
    deadline = time.time() + WAIT_TIMEOUT_S
    hits = 0
    t_send = None

    while time.time() < deadline:
        time.sleep(0.25)
        recent = [text for _, text in lines[-40:]]
        idle = [t for t in recent if "IDLE (mode=IDLE" in t or "IDLE  theta" in t]
        if not idle:
            continue
        found = re.search(r"theta=([-+0-9.]+) deg", idle[-1])
        if not found or abs(float(found.group(1))) >= ENGAGE_DEG:
            hits = 0
            continue
        hits += 1
        if hits < ENGAGE_HITS:
            continue
        sock = ws_send(CUBE_HOST, PORT, "MODE=BALANCE")
        t_send = time.time()
        print(f">>> MODE=BALANCE sent (theta was {found.group(1)} deg)")
        break

    if t_send is None:
        stop.set()
        thread.join(timeout=2)
        print("never saw a steady cube near balance - is it on WiFi, and on its edge?")
        return 1

    # The command only asks. The firmware still needs |theta| inside its own
    # engage window for 200 ms before it arms, and it announces that with
    # "ACTIVE - closed loop engaged". THAT is the moment to let go: release on
    # the send and the cube starts falling before the loop ever takes over.
    print("    keep holding...")
    seen_active = False
    end = time.time() + CAPTURE_S
    while time.time() < end:
        time.sleep(0.05)
        if not seen_active:
            for _, text in lines[-30:]:
                if "ACTIVE" in text:
                    seen_active = True
                    print("\n    >>> ENGAGED - LET GO NOW <<<\n")
                    break
    if not seen_active:
        print("    never engaged - theta stayed outside the arm window")

    stop.set()
    thread.join(timeout=2)
    sock.close()

    with open(out_path, "w", encoding="utf-8") as handle:
        for stamp, text in lines:
            handle.write(f"{stamp - t_send:+7.3f}  {text}\n")

    active = [t for _, t in lines if ",3," in t and t.lstrip("+-0123456789. ").startswith("BCSV")]
    print(f"wrote {out_path}  ({len(lines)} lines, {len(active)} ACTIVE samples)")
    for _, text in lines:
        if "FAULT" in text or "ACTIVE" in text:
            print("   ", text.strip())
    return 0


if __name__ == "__main__":
    sys.exit(main())
