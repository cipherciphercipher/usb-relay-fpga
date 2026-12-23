"""Write a bitstream to the Cynthion's configuration flash, and prove it is there.

    python syn/store_flash.py check   FILE      compare the flash with FILE, change nothing
    python syn/store_flash.py write   FILE      erase, write, read back, repair, until it matches
    python syn/store_flash.py restart           have the FPGA load itself from the flash

Why not `apollo flash-program`: it sends a few thousand USB requests and has no retry, and
on the PC this was written on one of them failed every few hundred ("Entity not found").
One failure ends the whole write with the flash half written.  Here every step is retried, the connection is
opened again after a failure, and nothing counts as done until it has been read back.

Run it with the Python that has apollo_fpga (the FPGA tools' own environment), with the
board's debug controller on the bus (press PROGRAM first).
"""

import sys
import time

import usb.core

from apollo_fpga import ApolloDebugger

PAGE = 256
SECTOR = 4096
TRIES = 12


class Flash:
    """The board's flash through the debug controller, reopened whenever a request fails."""

    def __init__(self):
        self.device = None
        self.jtag = None
        self.prog = None
        self.failures = 0
        self.open(first=True)

    def open(self, first=False):
        last = None
        for attempt in range(TRIES):
            try:
                self.close()
                self.device = ApolloDebugger(force_offline=True)
                if first:
                    with self.device.jtag as jtag:              # the FPGA must not drive the flash itself
                        self.device.create_jtag_programmer(jtag).unconfigure()
                    first = False
                self.jtag = self.device.jtag
                self.jtag.__enter__()
                self.prog = self.device.create_jtag_programmer(self.jtag)
                self.prog._enter_background_spi()
                *_, flash_id = self.prog._background_spi_transfer([self.prog.FlashOpcode.READ_ID, 0, 0, 0, 0])
                if flash_id in (0x00, 0xFF):
                    raise IOError("the flash does not answer")
                return
            except (usb.core.USBError, IOError, OSError) as error:
                last = error
                time.sleep(0.5 + 0.3 * attempt)
        raise SystemExit(f"cannot reach the board's debug controller: {last}")

    def close(self):
        try:
            if self.jtag is not None:
                self.jtag.__exit__(None, None, None)
        except Exception:
            pass
        try:
            if self.device is not None:
                self.device.close()
        except Exception:
            pass
        self.jtag = self.prog = self.device = None

    def do(self, what, *args):
        """Run one step; after a failed request open the connection again and repeat it."""
        last = None
        for attempt in range(TRIES):
            try:
                return what(self, *args)
            except (usb.core.USBError, IOError, OSError) as error:
                last = error
                self.failures += 1
                time.sleep(0.3)
                self.open()
        raise SystemExit(f"a step failed {TRIES} times in a row: {last}")


def read(flash, address, size):
    out = bytearray()
    while len(out) < size:
        n = min(PAGE, size - len(out))
        out += bytes(flash.prog._flash_read_page(address + len(out), n))
    return bytes(out)


def erase_sector(flash, address):
    p = flash.prog
    p._enable_writing_to_flash()
    p._background_spi_transfer([p.FlashOpcode.ERASE_SEC_4K, *address.to_bytes(3, "big")], ignore_response=True)
    p._flash_wait_for_completion()


def write_page(flash, address, data):
    flash.prog._flash_write_page(address, bytearray(data))


def sectors_of(image):
    for start in range(0, len(image), SECTOR):
        yield start, image[start:start + SECTOR]


def check(flash, image, say=True):
    """Addresses of the 4 KB sectors whose contents differ from the image."""
    bad = []
    for start, want in sectors_of(image):
        if flash.do(read, start, len(want)) != want:
            bad.append(start)
        if say and start % (64 * SECTOR) == 0:
            print(f"  read back {start // 1024:4d} of {len(image) // 1024} KB", flush=True)
    return bad


def write_sector(flash, start, want):
    """Erase one sector and write it, as often as it takes for it to read back right."""
    for attempt in range(TRIES):
        flash.do(erase_sector, start)
        if flash.do(read, start, len(want)) != b"\xFF" * len(want):
            continue                                    # the erase did not take: again
        for off in range(0, len(want), PAGE):
            page = want[off:off + PAGE]
            if page != b"\xFF" * len(page):
                flash.do(write_page, start + off, page)
        if flash.do(read, start, len(want)) == want:
            return
    raise SystemExit(f"the sector at {start:#x} would not take its contents")


def main():
    mode = sys.argv[1] if len(sys.argv) > 1 else ""
    if mode == "restart":
        device = None
        for attempt in range(TRIES):
            try:
                device = ApolloDebugger(force_offline=True)
                device.soft_reset()
                device.allow_fpga_takeover_usb()
                print("the FPGA was told to load itself from the flash")
                return
            except (usb.core.USBError, IOError, OSError) as error:
                last = error
                time.sleep(0.5)
        raise SystemExit(f"could not restart the FPGA: {last}")
    if mode not in ("check", "write") or len(sys.argv) != 3:
        raise SystemExit(__doc__.strip())
    image = open(sys.argv[2], "rb").read()
    flash = Flash()
    started = time.time()
    if mode == "check":
        bad = check(flash, image)
        print(f"{len(bad)} of {(len(image) + SECTOR - 1) // SECTOR} sectors differ from {sys.argv[2]}"
              + (f"; first at {bad[0]:#x}" if bad else ": the flash holds this file"))
        flash.close()
        sys.exit(1 if bad else 0)
    count = (len(image) + SECTOR - 1) // SECTOR
    for i, (start, want) in enumerate(sectors_of(image)):
        if flash.do(read, start, len(want)) != want:    # sectors that are already right are left alone
            write_sector(flash, start, want)
        if i % 8 == 0:
            print(f"  written and read back {i + 1} of {count} sectors"
                  f" ({flash.failures} failed requests repeated so far)", flush=True)
    bad = check(flash, image, say=False)                # once more, the whole of it
    for start in bad:
        write_sector(flash, start, image[start:start + SECTOR])
    bad = check(flash, image, say=False)
    flash.close()
    print(f"{len(image)} bytes in {time.time() - started:.0f} s; {flash.failures} failed requests were repeated;"
          f" sectors that differ after the final read-back: {len(bad)}")
    sys.exit(1 if bad else 0)


if __name__ == "__main__":
    main()
