"""Drive Renode over its monitor port for the M1 benchmark scenario.

boot + N s virtual, MIIO host answering every 20 ms like sim/renode/tests/MiioHost.py
(same rules, same per-byte WriteChar injection), or one RunFor with no host.
Prints JSON with wall times and counters.  Standard library only.
"""
import json, os, re, socket, subprocess, sys, time

renode, resc, elf, mode, seconds, port, work = sys.argv[1:8]
seconds = float(seconds)
port = int(port)
advance = os.environ.get("ADVANCE_IMMEDIATELY") == "1"
uart_log = os.path.join(work, f"usart1-{os.getpid()}.bin")
cfg = os.path.join(work, "renode.config")

t_launch = time.monotonic()
proc = subprocess.Popen([renode, "--disable-gui", "--plain", "--port", str(port), "--config", cfg],
                        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, cwd=work)
sock = None
for _ in range(600):
    try:
        sock = socket.create_connection(("127.0.0.1", port))
        break
    except OSError:
        time.sleep(0.1)
if sock is None:
    proc.kill()
    sys.exit("renode monitor did not open")
buf = b""
PROMPT = re.compile(rb"\(([A-Za-z0-9_-]+)\) $")

def read_prompt():
    global buf
    while True:
        m = PROMPT.search(buf)
        if m:
            out, buf = buf[:m.start()], buf[m.end():]
            return out.decode("latin-1")
        chunk = sock.recv(65536)
        if not chunk:
            raise SystemExit("monitor closed")
        # drop telnet negotiation
        chunk = re.sub(rb"\xff[\xfb-\xfe].", b"", chunk)
        buf += chunk

def cmd(c):
    sock.sendall(c.encode() + b"\n")
    return read_prompt()

read_prompt()
for c in filter(None, os.environ.get("PRE_CMDS", "").split(";;")):
    print("pre:", cmd(c).strip()[-200:], file=sys.stderr)
cmd(f'$elf=@{elf}')
cmd(f'include @{resc}')
if advance:
    cmd("emulation SetAdvanceImmediately true")
for c in filter(None, os.environ.get("POST_CMDS", "").split(";;")):
    print("post:", cmd(c).strip()[-300:], file=sys.stderr)
open(uart_log, "wb").close()
cmd(f"sysbus.usart1 CreateFileBackend @{uart_log} true")
t_ready = time.monotonic()

lines, polls, carry, offset, now = [], 0, "", 0, 0

def answer(line):
    global polls
    w = line.split(" ")
    if w[0] in ("model", "ble_config", "mcu_version", "restore", "properties_changed", "result"):
        return "ok"
    if w[0] == "event_occured" and len(w) == 3:
        return "ok"
    if line == "net":
        return "offline"
    if line == "time posix":
        return "0"
    if line == "get_down":
        polls += 1
        return "down none"
    return None

if mode == "host":
    steps = int(seconds * 1000 / 20)
    for _ in range(steps):
        cmd('emulation RunFor "0.02"')
        now += 20
        with open(uart_log, "rb") as h:
            h.seek(offset)
            data = h.read()
        offset += len(data)
        parts = (carry + data.decode("latin-1")).split("\r")
        carry = parts[-1]
        for raw in parts[:-1]:
            line = raw.lstrip("\n")
            if not line:
                continue
            lines.append((now, line))
            reply = answer(line)
            if reply is not None:
                for b in (reply + "\r").encode("latin-1"):
                    cmd(f"sysbus.usart1 WriteChar 0x{b:02x}")
else:
    cmd(f'emulation RunFor "{seconds}"')
t_done = time.monotonic()
instr = cmd("cpu ExecutedInstructions").strip()
vt = cmd("emulation GetTimeSourceInfo").strip()
try:
    sock.sendall(b"quit\n")
except OSError:
    pass
try:
    proc.wait(timeout=30)
except subprocess.TimeoutExpired:
    proc.kill()
print(json.dumps({
    "mode": mode, "advance_immediately": advance, "virtual_s": seconds,
    "startup_s": round(t_ready - t_launch, 3), "run_wall_s": round(t_done - t_ready, 3),
    "executed_instructions": instr, "miio_lines": len(lines), "polls_answered": polls,
    "first_lines": lines[:4], "time_source": vt.splitlines()[:6],
}))
