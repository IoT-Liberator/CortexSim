"""Tests of cortexsim_cosim.py: the client on its own against a scripted peer, then with the emulator and
the probe firmware of probes/cosim.

    CORTEXSIM_COSIM=target/release/cortexsim-cosim CORTEXSIM_COSIM_PROBE=.../probe-cosim \\
        python3 -m unittest tools/test_cortexsim_cosim.py

`cortexsim-cosim` serves one synthetic board; `cargo test -p cortexsim-run --test cosim` builds both and runs
this file.
"""
import os
import subprocess
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from cortexsim_cosim import Cosim, CosimError, binary, data, elf  # noqa: E402

SERVER = os.environ.get('CORTEXSIM_COSIM')
PROBE = os.environ.get('CORTEXSIM_COSIM_PROBE')

# A peer that answers `hello`, then with the given lines ('#' becomes the request's id).
PEER = r'''
import json, sys
answers = ['{"id":#,"ok":true,"protocol":%s,"version":"0","boards":[]}'] + sys.argv[1:]
for answer in answers:
    line = sys.stdin.readline()
    if not line:
        break
    sys.stderr.flush()
    sys.stdout.write(answer.replace('#', str(json.loads(line)['id'])) + '\n')
    sys.stdout.flush()
'''


def peer(*answers, protocol=1):
    return Cosim([sys.executable, '-c', PEER % protocol, *answers])


class ClientAlone(unittest.TestCase):
    def test_a_run_keeps_the_bytes_their_times_and_the_events(self):
        with peer('{"id":#,"ok":true,"now_ns":20,"uart":{"1":{"hex":"4142","ns":[7,19]},"6":{"hex":"00","ns":[9]}},'
                  '"resets":[{"ns":3,"cause":"IWDG"}],"traps":[{"ns":5,"addr":"0x08000010"}],"halted":true}') as c:
            c.run_ns(20)
            self.assertEqual((c.now_ns, c.halted), (20, True))
            self.assertEqual(c.take_stamped(1), [(7, 0x41), (19, 0x42)])
            self.assertEqual((c.take(1), c.take(6)), (b'', b'\0'))
            self.assertEqual(c.resets, [(3, 'IWDG')])
            self.assertEqual(c.traps, [(5, 0x08000010)])

    def test_an_error_is_raised_and_what_came_before_it_is_kept(self):
        with peer('{"id":#,"ok":false,"error":{"kind":"fault","message":"m","pc":"0x1"},"now_ns":4,'
                  '"uart":{"1":{"hex":"41","ns":[2]}},"resets":[],"traps":[],"halted":false}') as c:
            with self.assertRaises(CosimError) as e:
                c.run_ns(20)
            self.assertEqual((e.exception.kind, e.exception.detail['pc'], c.now_ns, c.take(1)), ('fault', '0x1', 4, b'A'))

    def test_a_peer_that_ends_is_an_error(self):
        with peer() as c, self.assertRaises(CosimError) as e:
            c.run_ns(1)
        self.assertEqual(e.exception.kind, 'closed')

    def test_a_reply_to_something_else_is_an_error(self):
        with peer('{"id":77,"ok":true}') as c, self.assertRaises(CosimError) as e:
            c.reset()
        self.assertEqual(e.exception.kind, 'internal')

    def test_another_protocol_is_refused(self):
        with self.assertRaises(CosimError) as e:
            peer(protocol=2)
        self.assertEqual(e.exception.kind, 'state')


@unittest.skipUnless(SERVER and PROBE, 'CORTEXSIM_COSIM and CORTEXSIM_COSIM_PROBE are not set')
class WithTheEmulator(unittest.TestCase):
    # The board under test and what a suite for another one overrides: its
    # name, the 16 bytes its EEPROM starts with at 0x20 and the input that
    # drives the contact the probe reads (PB4).
    BOARD = 'synthetic'
    EEPROM_AT_0X20 = b'\xff' * 16
    CONTACT = 'contact_open'
    SECTOR = 0x08010000

    def setUp(self):
        self.c = Cosim(SERVER)
        self.addCleanup(self.c.close)
        self.c.open(self.BOARD, [elf(PROBE)])

    def ask(self, content, ms=2):
        self.c.send(1, content)
        self.c.run_ms(ms)
        return self.c.take(1)

    def fails(self, kind, call, *args, **kwargs):
        with self.assertRaises(CosimError) as e:
            call(*args, **kwargs)
        self.assertEqual(e.exception.kind, kind, e.exception)
        return e.exception

    def test_time_is_exact_and_bytes_are_stamped_at_line_rate(self):
        self.c.run_ms(1)
        self.assertEqual(self.c.take(1), b'C')
        self.c.send(1, b'abc')
        self.c.run_us(1500)
        self.assertEqual(self.c.now_ns, 2_500_000)
        got = self.c.take_stamped(1)
        self.assertEqual(bytes(b for _, b in got), b'abc')
        # In and out again at 16 MHz / 139: 86.875 us per byte, plus the loop's reaction.
        first = got[0][0] - 1_000_000
        self.assertTrue(2 * 86_875 <= first <= 2 * 86_875 + 5_000, first)
        self.assertTrue(all(b - a in range(86_000, 88_000) for (a, _), (b, _) in zip(got, got[1:])), got)

    def test_small_steps_give_the_same_bytes_at_the_same_times(self):
        def run(step_us):
            self.c.open(self.BOARD, [elf(PROBE)])
            self.c.send(1, b'hello', at_ns=1_234_000)
            for _ in range(4000 // step_us):
                self.c.run_us(step_us)
            return self.c.now_ns, self.c.take_stamped(1)
        whole = run(4000)
        self.assertEqual(bytes(b for _, b in whole[1]), b'Chello')
        self.assertEqual(run(10), whole)
        self.assertEqual(run(4000), whole)

    def test_a_scheduled_send_starts_at_its_time(self):
        self.c.send(1, b'z', at_ns=5_000_000)
        self.c.send(1, b'y', at_ns=3_000_000)
        self.c.run_ms(3)
        self.assertEqual(self.c.take(1), b'C')
        self.c.run_ms(3)
        self.assertEqual([(t // 1_000_000, b) for t, b in self.c.take_stamped(1)], [(3, ord('y')), (5, ord('z'))])
        self.fails('request', self.c.send, 1, b'x', at_ns=1)

    def test_every_uart_is_reported(self):
        self.assertEqual(self.ask(b'L'), b'C')
        self.assertEqual(self.c.take(2), b'log')

    def test_flash_program_trap_release_and_power_cut(self):
        self.c.run_ms(1)
        self.c.trap(self.SECTOR + 3)
        self.assertEqual(self.ask(b'F', 100), b'C')
        self.assertEqual(self.c.traps, [])
        self.assertTrue(self.c.reg_read(0x40023C0C) >> 16 & 1, 'the erase is under way')
        self.c.run_ms(3000)
        self.assertEqual([t.addr for t in self.c.traps], [self.SECTOR + 3])
        self.assertTrue(self.c.halted)
        self.assertEqual(self.c.now_ns, 3_101_000_000)
        self.assertEqual(self.c.read(self.SECTOR, 5), b'\xa0\xa1\xa2\xa3\xff')
        self.assertEqual(self.ask(b'q'), b'', 'the core is held')
        self.c.release()
        self.c.run_ms(3)
        self.assertEqual(self.c.take(1), b'fq')
        self.assertEqual(self.c.read(self.SECTOR, 17), bytes(range(0xA0, 0xB0)) + b'\xff')
        self.fails('state', self.c.release)
        # The trap was one shot. The next write is cut: RAM is lost, flash is not.
        self.c.trap(self.SECTOR + 8)
        self.ask(b'F', 3000)
        self.assertEqual(len(self.c.traps), 2)
        self.c.send(1, b'lost')
        self.c.power_cut()
        self.assertEqual(self.c.word(0x20000100), 0)
        self.c.run_ms(2)
        self.assertEqual(self.c.take(1), b'C')
        self.assertEqual(self.c.read(self.SECTOR + 7, 3), b'\xa7\xa8\xff')
        self.assertEqual(self.ask(b'P'), b'\xa0')
        self.assertEqual(self.c.resets[-1].cause, 'power')
        self.assertEqual(self.c.reg_read(0x40023874) >> 25 & 7, 7, 'power-on flags')

    def test_a_power_cut_during_an_erase_tears_it(self):
        self.c.write(self.SECTOR, bytes(0x10000))
        self.c.run_ms(1)
        self.ask(b'F', 200)
        self.c.power_cut()
        got = self.c.read(self.SECTOR, 0x10000)
        self.assertTrue(got.startswith(b'\xff') and got.endswith(b'\0'))
        self.assertEqual(got, got.rstrip(b'\0') + bytes(0x10000 - len(got.rstrip(b'\0'))))
        self.c.run_ms(2)
        self.assertEqual(self.ask(b'a'), b'Ca')

    def test_a_trap_outlives_a_power_cut(self):
        self.c.trap(self.SECTOR)
        self.c.power_cut()
        self.ask(b'F', 3000)
        self.assertEqual(len(self.c.traps), 1)
        for i in range(4):
            self.c.trap(self.SECTOR + 0x100 + i)
        self.fails('state', self.c.trap, self.SECTOR)

    def test_resets_keep_ram(self):
        self.assertEqual(self.ask(b'R'), b'CW')
        self.c.reset()
        self.c.run_ms(1)
        self.assertEqual(self.c.take(1), b'W')
        self.assertEqual([r.cause for r in self.c.resets], ['SYSRESETREQ', 'NRST'])
        self.assertTrue(1_000_000 > self.c.resets[0].ns > 0)

    def test_an_application_without_its_loader_stays_halted_after_a_reset(self):
        self.c.open(self.BOARD, [elf(PROBE)], after_reset='halt')
        self.assertEqual(self.ask(b'R'), b'C')
        self.assertTrue(self.c.halted)
        self.c.power_cut()
        self.c.run_ms(1)
        self.assertEqual((self.c.take(1), self.c.halted), (b'C', False))

    def test_a_strict_stop_is_an_error_until_the_unit_starts_over(self):
        self.c.run_ms(1)
        self.c.send(1, b'aX')
        e = self.fails('strict', self.c.run_ms, 5)
        self.assertEqual(int(e.detail['addr'], 16) & ~3, 0x30000000)
        self.assertTrue(1_000_000 < self.c.now_ns < 6_000_000)
        self.assertEqual(self.fails('strict', self.c.run_ms, 5).detail, e.detail)
        self.assertEqual(self.c.status()['stopped'], 'strict')
        self.c.power_cut()
        self.c.run_ms(1)
        self.assertEqual(self.c.take(1)[-1:], b'C')

    def test_strict_accesses_can_be_listed_instead(self):
        self.c.open(self.BOARD, [elf(PROBE)], stop_on_strict=False)
        self.assertEqual(self.ask(b'Xa'), b'Ca')
        self.assertEqual([int(s['addr'], 16) & ~3 for s in self.c.strict], [0x30000000])

    def test_an_instruction_the_core_cannot_execute_is_a_fault(self):
        self.c.run_ms(1)
        self.c.send(1, b'U')
        e = self.fails('fault', self.c.run_ms, 5)
        self.assertIn('<Reset', e.message, 'the symbol')

    def test_memory_registers_and_core(self):
        self.c.write(0x20001000, b'\x78\x56\x34\x12')
        self.assertEqual(self.c.word(0x20001000), 0x12345678)
        self.assertEqual(self.c.byte(0x20001001), 0x56)
        self.assertEqual(self.c.word(0xE000ED08), 0x08000000)
        self.c.reg_write(0x40023830, 1 << 2)
        self.assertEqual(self.c.reg_read(0x40023830), 1 << 2)
        self.assertEqual(self.c.regs()[13], 0x20008000)
        self.fails('request', self.c.read, 0x08080000, 1)
        self.fails('request', self.c.read, 0x0807FFFF, 2)
        self.fails('request', self.c.write, 0x40023830, b'\0')
        self.fails('request', self.c.reg_read, 0x40023831)
        self.fails('strict', self.c.reg_read, 0x40027000)
        # Our own mistake is not the firmware's.
        self.c.run_ms(1)
        self.assertEqual(self.c.status()['strict_errors'], 0)

    def test_the_eeprom(self):
        size = 8192
        self.assertEqual(self.c.eeprom_read(0x20, 16), self.EEPROM_AT_0X20)
        self.c.eeprom_write(size - 2, b'\1\2')
        self.c.power_cut()
        self.assertEqual(self.c.eeprom_read(size - 3, 3), b'\xff\1\2')
        self.c.eeprom_blank()
        self.assertEqual(self.c.eeprom_read(0, size), b'\xff' * size)
        self.assertEqual(self.c.eeprom_counts()['data_writes'], 0)
        self.fails('request', self.c.eeprom_read, size)
        self.fails('request', self.c.eeprom_write, size - 1, b'ab')
        self.c.open(self.BOARD, [elf(PROBE)], eeprom=bytes(size))
        self.assertEqual(self.c.eeprom_read(7), b'\0')
        self.fails('request', self.c.open, self.BOARD, [elf(PROBE)], eeprom=b'short')

    def test_keys_contacts_and_values(self):
        self.assertEqual(self.ask(b'D'), b'C0')
        self.c.set(self.CONTACT, True)
        self.assertEqual(self.ask(b'D'), b'1')
        self.c.set(self.CONTACT, False)
        self.assertEqual(self.ask(b'D'), b'0')
        for name in self.c.board['inputs']:
            self.c.set(name, 1)
        self.fails('request', self.c.set, self.CONTACT, 2)
        self.fails('request', self.c.set, 'temperature_deci_c', 100000)
        self.fails('request', self.c.set, 'lid', 1)
        self.check_values_with_every_input_at_1()

    def check_values_with_every_input_at_1(self):
        self.c.run_ms(1)
        values = self.c.get()
        self.assertEqual((values['contact_open'], values['temperature_deci_c']), (1, 1))

    def test_images(self):
        # A flat image, and one put together from parts, run like the ELF.
        flat = self.c.read(0x08000000, 0x4000)
        self.c.open(self.BOARD, [data(flat, 0x08000000)])
        self.assertEqual(self.ask(b'a'), b'Ca')
        self.c.open(self.BOARD, [data(flat, 0x08000000), data(b'\x55', self.SECTOR)])
        self.assertEqual(self.ask(b'P'), b'C\x55')
        self.fails('load', self.c.open, self.BOARD, [binary('/nonexistent', 0x08000000)])
        self.fails('load', self.c.open, self.BOARD, [elf(__file__)])
        self.fails('load', self.c.open, self.BOARD, [data(b'\0' * 8, 0x0807FFFF)])
        self.fails('load', self.c.open, self.BOARD, [data(b'\0' * 8, 0x08010000)])
        self.fails('load', self.c.open, self.BOARD, [])
        self.fails('request', self.c.open, 'toaster', [])
        # A refused open leaves the unit that was there.
        self.assertEqual(self.ask(b'a'), b'a')

    def test_the_fifo_option_keeps_what_the_part_would_lose(self):
        for fifo, got in (None, b'Cq'), ([1], b'Cqwerty'):
            self.c.open(self.BOARD, [elf(PROBE)], rx_fifo=fifo)
            self.c.run_ms(1)
            self.c.trap(0x20000100)
            self.c.reset()
            self.c.run_ms(1)
            self.assertTrue(self.c.halted)
            self.c.send(1, b'qwerty')
            self.c.run_ms(2)
            self.c.release()
            self.c.run_ms(2)
            self.assertEqual(self.c.take(1).replace(b'W', b''), got)

    def test_tcp(self):
        server = subprocess.Popen([SERVER, '--tcp', '0'], stdout=subprocess.PIPE, text=True)
        self.addCleanup(server.stdout.close)
        host, port = server.stdout.readline().split()[-1].rsplit(':', 1)
        self.assertEqual(host, '127.0.0.1')
        with Cosim(address=(host, int(port))) as c:
            c.open(self.BOARD, [elf(PROBE)])
            c.run_ms(1)
            self.assertEqual(c.take(1), b'C')
        self.assertEqual(server.wait(timeout=10), 0)


if __name__ == '__main__':
    unittest.main()
