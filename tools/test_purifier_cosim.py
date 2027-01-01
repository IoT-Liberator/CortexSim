"""Tests of the purifier boards behind `purifier-cosim`, through cortexsim_cosim.py, with the probe firmware of
probes/cosim. The protocol itself is tested in test_cortexsim_cosim.py.

    CORTEXSIM_COSIM=target/release/purifier-cosim CORTEXSIM_COSIM_PROBE=.../probe-cosim \\
        python3 -m unittest tools/test_purifier_cosim.py

`cargo test -p cortexsim-purifier --test cosim` builds both and runs this file.
"""
import os
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from cortexsim_cosim import Cosim, CosimError, elf  # noqa: E402

SERVER = os.environ.get('CORTEXSIM_COSIM')
PROBE = os.environ.get('CORTEXSIM_COSIM_PROBE')


@unittest.skipUnless(SERVER and PROBE, 'CORTEXSIM_COSIM and CORTEXSIM_COSIM_PROBE are not set')
class OnThe3H(unittest.TestCase):
    def setUp(self):
        self.c = Cosim(SERVER)
        self.addCleanup(self.c.close)
        self.c.open('3h', [elf(PROBE)])

    def ask(self, content, ms=2):
        self.c.send(1, content)
        self.c.run_ms(ms)
        return self.c.take(1)

    def fails(self, kind, call, *args, **kwargs):
        with self.assertRaises(CosimError) as e:
            call(*args, **kwargs)
        self.assertEqual(e.exception.kind, kind, e.exception)
        return e.exception

    def test_the_board_resets_and_names_a_symbol(self):
        self.assertEqual(self.ask(b'R'), b'CW')
        self.c.reset()
        self.c.run_ms(1)
        self.assertEqual([r.cause for r in self.c.resets], ['SYSRESETREQ', 'NRST'])
        self.c.send(1, b'U')
        self.assertIn('<Reset', self.fails('fault', self.c.run_ms, 5).message)

    def test_the_eeprom(self):
        size = 8192
        self.assertEqual(self.c.eeprom_read(0x20, 16), b'smartmi_air_ma4\0')
        self.c.eeprom_write(size - 2, b'\1\2')
        self.c.power_cut()
        self.assertEqual(self.c.eeprom_read(size - 3, 3), b'\xff\1\2')
        self.c.eeprom_blank()
        self.assertEqual(self.c.eeprom_read(0, size), b'\xff' * size)
        self.assertEqual(self.c.eeprom_counts()['data_writes'], 0)
        self.fails('request', self.c.eeprom_read, size)
        self.fails('request', self.c.eeprom_write, size - 1, b'ab')
        self.c.open('3h', [elf(PROBE)], eeprom=bytes(size))
        self.assertEqual(self.c.eeprom_read(7), b'\0')
        self.fails('request', self.c.open, '3h', [elf(PROBE)], eeprom=b'short')

    def test_keys_contacts_and_values(self):
        self.assertEqual(self.ask(b'D'), b'C0')
        self.c.set('door_open', True)
        self.assertEqual(self.ask(b'D'), b'1')
        self.c.set('door_open', False)
        self.assertEqual(self.ask(b'D'), b'0')
        for name in self.c.board['inputs']:
            self.c.set(name, 1)
        self.fails('request', self.c.set, 'door_open', 2)
        self.fails('request', self.c.set, 'temperature_deci_c', 100000)
        self.fails('request', self.c.set, 'lid', 1)
        self.assertEqual(self.c.get()['fan_rpm'], 0)


if __name__ == '__main__':
    unittest.main()
