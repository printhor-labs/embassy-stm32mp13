#!/usr/bin/env python3
"""Runs examples one after the other from the RAM of the board, and prints what each logs: name:seconds ...

    cd examples/stm32mp13 && cargo build --release && cd ../..
    tools/run_examples.py blinky:2 selftest:14 selftest_clocks:16

The micro SD card must be out: each example restarts the board, which has to stop in its boot ROM.
"""
import os
import signal
import subprocess
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ELVES = os.path.join(ROOT, "examples/stm32mp13/target/armv7a-none-eabihf/release")
START = 30  # seconds to load it, with the boot loader


def waits():
    """Whether the board can take a program: in its boot ROM, in the boot loader, or running an example"""
    if any(name in port for port in os.listdir("/dev") for name in ("usbmodemfsbl", "usbmodemmp13example")):
        return True
    return "0483:df11" in subprocess.run(["dfu-util", "-l"], capture_output=True, text=True).stdout


def run(name, seconds):
    end = time.time() + 35  # an example that hung comes back by its watchdog
    while not waits() and time.time() < end:
        time.sleep(0.3)
    process = subprocess.Popen(
        [os.path.join(ROOT, "odyssey.py"), "run", "--console", os.path.join(ELVES, name)],
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, start_new_session=True,
        env={**os.environ, "PYTHONUNBUFFERED": "1"})
    os.set_blocking(process.stdout.fileno(), False)
    begin, started, output = time.time(), None, b""
    while process.poll() is None:
        output += process.stdout.read() or b""
        if started is None and b"--- /dev" in output:
            started = time.time()
        if time.time() - (started or begin) > (seconds if started else START):
            os.killpg(process.pid, signal.SIGINT)
            time.sleep(0.3)
            break
        time.sleep(0.05)
    output += process.stdout.read() or b""
    if process.poll() is None:
        process.kill()
    text = output.decode(errors="replace")
    print(text[text.find("bytes in"):] if "bytes in" in text else text[-900:], flush=True)


if len(sys.argv) < 2:
    sys.exit(__doc__)
for argument in sys.argv[1:]:
    name, _, seconds = argument.partition(":")
    print("=====", name, flush=True)
    run(name, float(seconds or 3))
