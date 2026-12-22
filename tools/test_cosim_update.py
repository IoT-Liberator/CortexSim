"""The 3H's whole MCU update driven through cortexsim_cosim.py, as sim/renode/tests/E2eUpdate.py of the
firmware repository drives it in Renode, and as crates/purifier/tests/e2e_update.rs does without the protocol.

The MCU boots from its own flash (the stand-in loader, the mode flag, a slot image). The ESP32's side is the
`update-host` process, built from the ESP32 firmware's sources. This file is the wire and the clock between
them. The inputs are the ones of e2e_update.rs, all built from the firmware repositories; without them the
tests are skipped:

    CORTEXSIM_COSIM, PEMU_E2E_STANDIN_DIR, PEMU_E2E_APP_SLOT, PEMU_E2E_APP_KEY, PEMU_E2E_HOST

The bootloader erases three sectors and programs a byte at a time, which takes seconds (Renode: none);
`Unit.silence` is the longest time the MCU sent nothing, from the stamps of its bytes.
"""
import os
import struct
import subprocess
import sys
import tempfile
import unittest
import zlib
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from cortexsim_cosim import Cosim, data  # noqa: E402

NEEDED = ('CORTEXSIM_COSIM', 'PEMU_E2E_STANDIN_DIR', 'PEMU_E2E_APP_SLOT', 'PEMU_E2E_APP_KEY', 'PEMU_E2E_HOST')
MISSING = [name for name in NEEDED if not os.environ.get(name)]

FLASH, FLASH_SIZE = 0x08000000, 0x80000
FLAG = 0x08008000
PRIMARY, PRIMARY_SIZE = 0x0800C000, 0x34000
SECONDARY, SECONDARY_SIZE = 0x08040000, 0x40000
APP_VECTORS = PRIMARY + 0x200
VTOR = 0xE000ED08
COPY_MIDDLE = 0x08015C00
QUANTUM_MS, TRANSFER_QUANTUM_MS = 20, 2
# What the bootloader's erases and byte writes add to the limits of the Renode suite.
COPY_MS = 8000

LINK_PHASE = ('idle', 'handover', 'transfer', 'ended', 'refused')
EXT_STATE = ('unknown', 'probing', 'armed', 'absent')
BOOT = ('not-run', 'waiting', 'not-seen', 'observed', 'confirmed', 'mismatch')
SENDER_PHASE = ('wait-poll', 'offered', 'blocks', 'ending', 'sent', 'stopped')


def flat(path, base, size):
    """The load segments of an ELF inside [base, base + size), erased flash elsewhere; and where they end."""
    content = Path(path).read_bytes()
    phoff, = struct.unpack_from('<I', content, 28)
    phentsize, phnum = struct.unpack_from('<HH', content, 42)
    out, end = bytearray(b'\xff' * size), 0
    for i in range(phnum):
        kind, offset, _, paddr, filesz = struct.unpack_from('<5I', content, phoff + i * phentsize)
        if kind == 1 and filesz:
            at = paddr - base
            assert 0 <= at and at + filesz <= size, 'segment at %08X' % paddr
            out[at:at + filesz] = content[offset:offset + filesz]
            end = max(end, at + filesz)
    return bytes(out), end


def crc(content):
    """CRC-32 without the usual inversions."""
    return zlib.crc32(content, 0xFFFFFFFF) ^ 0xFFFFFFFF


def standin_slot(path):
    body, end = flat(path, APP_VECTORS, PRIMARY_SIZE - 0x200)
    length = max(0x200 + end, 0x1001)
    length += -length % 4
    image = struct.pack('<I', length) + b'\xff' * 0x1F8 + body[:length - 0x200]
    return struct.pack('<I', crc(image[4:])) + image


class Unit:
    """The MCU in CortexSim, the ESP32's side as a process, one clock."""

    def __init__(self, image):
        self.scratch = tempfile.TemporaryDirectory()
        standin = Path(os.environ['PEMU_E2E_STANDIN_DIR'])
        self.boot = flat(standin / 'boot-standin', FLASH, 0x8000)[0]
        self.images = {'stock': standin_slot(standin / 'stock-app-standin'),
                       'app': Path(os.environ['PEMU_E2E_APP_SLOT']).read_bytes()}
        for name, slot in self.images.items():
            assert struct.unpack_from('<2I', slot) == (crc(slot[8:]), len(slot)), name
        stock = Path(self.scratch.name) / 'stock.slot.bin'
        stock.write_bytes(self.images['stock'])
        key = os.environ['PEMU_E2E_APP_KEY']
        key = Path(key).read_text().strip() if os.path.isfile(key) else key
        self.host = subprocess.Popen([os.environ['PEMU_E2E_HOST'], os.environ['PEMU_E2E_APP_SLOT'], str(stock), key],
                                     stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, bufsize=1)
        flash = bytearray(b'\xff' * FLASH_SIZE)
        flash[:0x8000] = self.boot
        flash[FLAG - FLASH] = 0
        flash[PRIMARY - FLASH:PRIMARY - FLASH + len(self.images[image])] = self.images[image]
        self.mcu = Cosim(os.environ['CORTEXSIM_COSIM'])
        # The stand-ins count on a receiver that queues, as Renode's does (docs/RENODE_COMPARISON.md).
        self.mcu.open('3h', [data(flash, FLASH)], rx_fifo=[1])
        self.now_ms, self.flowing, self.sent, self.status = 0, False, bytearray(), {}
        self.last_byte_ns, self.silence = 0, (0, 0)

    def close(self):
        self.mcu.close()
        self.host.stdin.write('quit\n')
        self.host.stdin.close()
        code = self.host.wait(timeout=10)
        self.host.stdout.close()
        self.scratch.cleanup()
        assert code == 0, 'the ESP32-side process ended with %d' % code

    def ask(self, line):
        self.host.stdin.write(line + '\n')
        self.host.stdin.flush()
        answer = self.host.stdout.readline().strip()
        assert answer, 'the ESP32-side process ended'
        return answer

    def quantum(self):
        ms = TRANSFER_QUANTUM_MS if self.flowing else QUANTUM_MS
        self.mcu.run_ms(ms)
        self.now_ms += ms
        stamped = self.mcu.take_stamped(1)
        for at, _ in stamped:
            self.silence = max(self.silence, (at - self.last_byte_ns, self.last_byte_ns))
            self.last_byte_ns = at
        received = bytes(b for _, b in stamped)
        self.sent += received
        fields = self.ask('step %d %s' % (self.now_ms, received.hex() or '-')).split()
        if fields[0] != '-':
            self.mcu.send(1, bytes.fromhex(fields[0]))
        self.status = dict(f.split('=', 1) for f in fields[1:])
        self.flowing = bool(received) and fields[0] != '-' and self.status['sender'] == '2'

    def run_until(self, what, limit_ms, condition):
        end = self.now_ms + limit_ms
        while self.now_ms < end:
            self.quantum()
            if condition():
                return
        raise AssertionError('not reached within %d ms: %s; %s; the MCU last sent %r' % (
            limit_ms, what, self.status, bytes(self.sent[-64:])))

    def link(self):
        return LINK_PHASE[int(self.status['phase'])]

    def verdict(self):
        return BOOT[int(self.status['boot'])]

    def flag(self):
        return self.mcu.byte(FLAG)

    def holds(self, slot, name):
        base, size = {'primary': (PRIMARY, PRIMARY_SIZE), 'staging': (SECONDARY, SECONDARY_SIZE)}[slot]
        content = self.images[name]
        if slot == 'staging':
            content += b'\x1a' * (-len(content) % 128)
        return self.mcu.read(base, size) == content + b'\xff' * (size - len(content))


@unittest.skipIf(MISSING, 'not set: ' + ', '.join(MISSING))
class Update(unittest.TestCase):
    def power_on_with(self, image):
        self.u = Unit(image)
        self.addCleanup(self.u.close)
        return self.u

    def stock_application_should_be_running(self):
        u = self.u
        u.sent.clear()
        u.run_until('three polls of an application', 3000 + COPY_MS,
                    lambda: u.sent.count(b'get_down\r') >= 3 and u.mcu.word(VTOR) == APP_VECTORS)
        self.assertNotEqual(EXT_STATE[int(u.status['ext'])], 'armed')
        self.assertTrue(u.holds('primary', 'stock'))
        self.assertEqual(u.flag(), 0)

    def this_firmware_should_be_running(self):
        u = self.u
        u.sent.clear()
        u.run_until('service 91 and a version', 15000 + COPY_MS,
                    lambda: EXT_STATE[int(u.status['ext'])] == 'armed' and u.status['version'] != '-')
        self.assertTrue(u.holds('primary', 'app'))
        self.assertEqual(u.flag(), 0)

    def install(self, image):
        self.assertEqual(self.u.ask('install %s %d' % (image, self.u.now_ms)), 'ok')

    def transfer_should_complete(self):
        self.u.run_until('link ended', 90000, lambda: self.u.link() == 'ended')
        self.assertEqual((SENDER_PHASE[int(self.u.status['sender'])], self.u.status['error'], self.u.status['percent']),
                         ('sent', '0', '100'))

    def bootloader_should_be_untouched(self):
        self.assertEqual(self.u.mcu.read(FLASH, 0x8000), self.u.boot)
        self.assertEqual(self.u.mcu.read(FLAG + 1, 0x3FFF), b'\xff' * 0x3FFF)

    def report_silence(self, what):
        ns, at = self.u.silence
        print('%s: the MCU was silent for %.1f ms, from %.1f ms on' % (what, ns / 1e6, at / 1e6))
        # Three sector erases and the copy are in it: it is seconds, whatever the image.
        self.assertGreater(ns, 3_000_000_000)

    def test_upgrade(self):
        """The MCU's half of the upgrade, and how long the bootloader's copy keeps the line silent. What the ESP32's
        side concludes (`verdict`) is printed here and required in e2e_update.rs."""
        u = self.power_on_with('stock')
        self.stock_application_should_be_running()
        u.sent.clear()
        self.install('app')
        self.transfer_should_complete()
        self.assertEqual(u.sent.count(b'result '), 2)
        u.silence = (0, 0)
        self.this_firmware_should_be_running()
        self.report_silence('upgrade')
        u.run_until('a verdict', 15000, lambda: u.verdict() in ('observed', 'confirmed', 'mismatch'))
        print('upgrade: verdict %s' % u.verdict())
        self.assertTrue(u.holds('staging', 'app'))
        self.bootloader_should_be_untouched()

    def test_downgrade(self):
        u = self.power_on_with('app')
        self.this_firmware_should_be_running()
        u.sent.clear()
        self.install('stock')
        u.run_until('the flag', 12000, lambda: u.link() == 'transfer' and u.flag() != 0)
        self.transfer_should_complete()
        self.assertEqual(u.sent.count(b'result '), 1)
        u.silence = (0, 0)
        self.stock_application_should_be_running()
        self.report_silence('downgrade')
        u.run_until('verdict observed', 15000, lambda: u.verdict() == 'observed')
        self.assertTrue(u.holds('staging', 'stock'))
        self.bootloader_should_be_untouched()

    def test_power_cut_during_the_transfer(self):
        u = self.power_on_with('app')
        self.this_firmware_should_be_running()
        self.install('stock')
        u.run_until('40 %', 30000, lambda: u.link() == 'transfer' and int(u.status['percent']) >= 40)
        u.mcu.power_cut()
        self.assertEqual(u.flag(), 0xFF)
        u.run_until('link ended', 40000, lambda: u.link() == 'ended')
        self.assertEqual(SENDER_PHASE[int(u.status['sender'])], 'stopped')
        u.run_until('the flag is cleared', 30000, lambda: u.flag() == 0)
        self.this_firmware_should_be_running()
        self.assertFalse(u.holds('staging', 'stock'))
        self.install('stock')
        self.transfer_should_complete()
        self.stock_application_should_be_running()
        self.bootloader_should_be_untouched()

    def test_power_cut_during_the_copy(self):
        u = self.power_on_with('stock')
        self.stock_application_should_be_running()
        self.install('app')
        self.transfer_should_complete()
        u.mcu.trap(COPY_MIDDLE)
        u.run_until('the trap', 2000 + COPY_MS, lambda: u.mcu.traps)
        self.assertTrue(u.mcu.halted)
        self.assertTrue(u.holds('staging', 'app'))
        self.assertFalse(u.holds('primary', 'app') or u.holds('primary', 'stock'))
        u.mcu.power_cut()
        self.this_firmware_should_be_running()
        self.assertTrue(u.holds('staging', 'app'))
        self.bootloader_should_be_untouched()


if __name__ == '__main__':
    unittest.main()
