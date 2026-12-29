#!/usr/bin/env python3
"""Host tool of the STM32MP13 (Odyssey STM32MP135D): images for the boot ROM, and loading into the RAM.

  odyssey.py image FSBL.elf OUT.stm32     the image the boot ROM takes (STM32 header v2)
  odyssey.py boot  FSBL.elf               loads the boot loader into the SYSRAM through the USB
                                          DFU of the ROM (no jumpers on J2: "forced USB")
  odyssey.py load  APP.elf                loads an application through the boot loader and runs it
  odyssey.py run   [--console] APP.elf    both, whichever of the two the board waits for (the boot loader
                                          of printhor-labs-stm32mp13-fsbl/, built with `cargo build --release`).
                                          --console: then shows the serial port of the application
  odyssey.py firmware APP.elf OUT.img     the firmware package: the boot loader and the
                                          firmware, for the SD card or the USB disk of the board
  odyssey.py cmd   "r 0x50081000"         a command of the console of the boot loader

This one writes to the micro SD card of the board, through the boot loader:

  odyssey.py flash PACKAGE.img|APP.elf    installs a firmware, and restarts the board

Only the standard library, dfu-util and an objcopy (rust-objcopy, or the llvm-objcopy of the llvm-tools
component) are needed."""

import glob, os, select, shutil, struct, subprocess, sys, tempfile, termios, time, tty, zlib

SYSRAM = 0x2FFE0000
DDR = 0xC0000000
MPU_HZ = 1_000_000_000
PACKAGE = 0xC8000000  # where the boot loader takes the packages (src/package.rs of the boot loader)
FSBL = os.path.join(os.path.dirname(os.path.abspath(__file__)), "printhor-labs-stm32mp13-fsbl/target/thumbv7a-none-eabihf/release/fsbl")
ROM_DFU = "0483:df11"


def objcopy():
    if shutil.which("rust-objcopy"):
        return "rust-objcopy"
    sysroot = subprocess.check_output(["rustc", "--print", "sysroot"], text=True).strip()
    found = glob.glob(f"{sysroot}/lib/rustlib/*/bin/llvm-objcopy")
    if not found:
        sys.exit("error: no objcopy: rustup component add llvm-tools")
    return found[0]


def elf_image(path):
    """(entry point, bytes from the load address)"""
    with open(path, "rb") as f:
        head = f.read(52)
    if head[:4] != b"\x7fELF":
        sys.exit(f"error: {path} is not an ELF file")
    entry = struct.unpack_from("<I", head, 24)[0]
    with tempfile.TemporaryDirectory() as tmp:
        out = os.path.join(tmp, "image.bin")
        subprocess.check_call([objcopy(), "-O", "binary", path, out])
        with open(out, "rb") as f:
            return entry, f.read()


def stm32_image(elf):
    entry, code = elf_image(elf)
    if entry != SYSRAM:
        sys.exit(f"error: the entry point is {entry:#x}, not the SYSRAM: is it the boot loader?")
    code += bytes(-len(code) % 512)
    if len(code) > 128 * 1024 - 512:
        sys.exit(f"error: {len(code)} bytes do not fit in the SYSRAM")
    header = struct.pack("<4s64sI4sIIIIIIIII16s4sI376s",
        b"STM2", b"", sum(code) & 0xFFFFFFFF, bytes([0, 0, 2, 0]), len(code), entry, 0, SYSRAM, 0, 0,
        1 << 31, 0x180, 0x10, b"", b"ST\xff\xff", 0x180, b"")
    assert len(header) == 512
    return header + code


def package(elf):
    """The boot loader and a firmware, as src/package.rs of the boot loader reads them"""
    entry, code = elf_image(elf)
    if entry != DDR:
        sys.exit(f"error: the entry point is {entry:#x}, not the DDR")
    loader = stm32_image(built_loader())
    code += bytes(-len(code) % 512)
    header = struct.pack("<8sIIII", b"PRNTHOR2", len(loader), len(code), zlib.crc32(loader), zlib.crc32(code))
    return header.ljust(512, b"\0") + loader + code


def built_loader():
    if not os.path.exists(FSBL):
        sys.exit("error: build the boot loader first: cargo build --release, in " + FSBL.split("/target/")[0])
    return FSBL


def ports():
    return glob.glob("/dev/cu.usbmodem*") + glob.glob("/dev/serial/by-id/*")


def boot(elf):
    image = stm32_image(elf)
    with tempfile.NamedTemporaryFile(suffix=".stm32") as f:
        f.write(image)
        f.flush()
        subprocess.check_call(["dfu-util", "-d", ROM_DFU, "-a", "0", "-D", f.name])
        # The ROM runs it when the host detaches
        subprocess.call(["dfu-util", "-d", ROM_DFU, "-a", "0", "-e"])


class Port:
    def __init__(self, wait=10):
        end = time.time() + wait
        while True:
            ports = glob.glob("/dev/cu.usbmodemfsbl*") + glob.glob("/dev/serial/by-id/*printhor-fsbl*")
            if ports:
                break
            if time.time() > end:
                sys.exit("error: the board does not wait for an application. Take the micro SD card out and press the "
                         "reset, or connect the USB with the USER button pressed")
            time.sleep(0.1)
        self.fd = os.open(ports[0], os.O_RDWR | os.O_NOCTTY)
        tty.setraw(self.fd)
        termios.tcflush(self.fd, termios.TCIOFLUSH)

    def reply(self, timeout=5):
        text = b""
        while not text.endswith((b"ok\n", b"ready\n")) and b"error" not in text:
            if not select.select([self.fd], [], [], timeout)[0]:
                sys.exit(f"error: no reply ({text!r})")
            text += os.read(self.fd, 4096)
        return text.decode(errors="replace")

    def command(self, line, timeout=5):
        os.write(self.fd, line.encode() + b"\n")
        return self.reply(timeout)

    def load(self, address, data):
        reply = self.command(f"load {address:#x} {len(data)} {zlib.crc32(data):#x}")
        if "error" in reply:
            sys.exit(reply)
        view = memoryview(data)
        while view:
            view = view[os.write(self.fd, view[:16384]):]
        reply = self.reply()
        if "error" in reply:
            sys.exit(reply)


    def checked(self, line, timeout=30):
        reply = self.command(line, timeout)
        if "error" in reply:
            sys.exit(f"{line}: {reply}")
        return reply


def flash(path):
    with open(path, "rb") as f:
        data = f.read()
    if data[:4] == b"\x7fELF":
        data = package(path)
    port = loader_port()
    port.load(PACKAGE, data)
    port.checked(f"install {len(data)}")
    print("installed")
    port.command("reset")


def loader_port():
    """The boot loader, loaded first if the board waits in the DFU of its ROM"""
    waiting = lambda: ROM_DFU in subprocess.run(["dfu-util", "-l"], capture_output=True, text=True).stdout
    if not waiting():
        # An example that runs: it restarts the board when told to
        for port in (p for p in ports() if "mp13example" in p):
            fd = os.open(port, os.O_RDWR | os.O_NOCTTY)
            os.write(fd, b"reset\n")
            time.sleep(0.2)
            os.close(fd)
            end = time.time() + 6
            while not waiting() and not any("fsbl" in p for p in ports()) and time.time() < end:
                time.sleep(0.2)
    if waiting():
        boot(built_loader())
    return Port()


def console(known):
    """The serial port the application opens, until it is gone or Ctrl-C"""
    end = time.time() + 5
    while not (new := [p for p in ports() if p not in known and "fsbl" not in p]):
        if time.time() > end:
            return print("(the application has no USB serial port)")
        time.sleep(0.1)
    print(f"--- {new[0]} (Ctrl-C leaves it running)")
    try:
        # A low power mode takes the port away for a moment
        while time.time() < end:
            try:
                fd = os.open(new[0], os.O_RDWR | os.O_NOCTTY)
            except OSError:
                time.sleep(0.05)
                continue
            try:
                tty.setraw(fd)
                # The host may stop reading a port whose board slept: silent for a while, it is opened again
                while select.select([fd], [], [], 3)[0] and (data := os.read(fd, 4096)):
                    sys.stdout.write(data.decode(errors="replace").replace("\r\n", "\n"))
                    sys.stdout.flush()
            except (OSError, termios.error):
                pass
            os.close(fd)
            end = time.time() + 20
    except KeyboardInterrupt:
        pass
    print()


def load(elf):
    entry, code = elf_image(elf)
    port = Port()
    if f"mpu {MPU_HZ} " not in port.command("id"):  # the supplies, the clocks and the DDR
        reply = port.command("up")
        if "error" in reply:
            sys.exit(reply)
    start = time.time()
    port.load(entry, code)
    print(f"{len(code)} bytes in {time.time() - start:.2f} s")
    print(port.checked(f"go {entry:#x}"), end="")


def main(args):
    match args:
        case ["image", elf, out]:
            with open(out, "wb") as f:
                f.write(stm32_image(elf))
        case ["firmware", elf, out]:
            data = package(elf)
            with open(out, "wb") as f:
                f.write(data)
        case ["flash", path]:
            flash(path)
        case ["boot", elf]:
            boot(elf)
        case ["load", elf]:
            load(elf)
        case ["run", elf]:
            loader_port()
            load(elf)
        case ["run", "--console", elf]:
            loader_port()
            known = ports()
            load(elf)
            console(known)
        case ["cmd", *lines] if lines:
            port = Port()
            for line in lines:
                print(port.command(line, 30), end="")
        case _:
            sys.exit(__doc__)


main(sys.argv[1:])
