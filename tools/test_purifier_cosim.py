"""Tests of the purifier boards behind `purifier-cosim`, through cortexsim_cosim.py, with the probe firmware of
probes/cosim. The protocol tests of test_cortexsim_cosim.py run here again on the 3H, through
`purifier-cosim`: the board's own implementation of the interface answers them.

    CORTEXSIM_COSIM=target/release/purifier-cosim CORTEXSIM_COSIM_PROBE=.../probe-cosim \\
        python3 -m unittest tools/test_purifier_cosim.py

`cargo test -p cortexsim-purifier --test cosim` builds both and runs this file.
"""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import test_cortexsim_cosim as protocol  # noqa: E402


class OnThe3H(protocol.WithTheEmulator):
    """Every protocol test, on the 3H (skipped without the server and the probe, as there)."""

    BOARD = '3h'
    EEPROM_AT_0X20 = b'smartmi_air_ma4\0'
    CONTACT = 'door_open'

    def check_values_with_every_input_at_1(self):
        self.assertEqual(self.c.get()['fan_rpm'], 0)

    def test_the_board_resets_and_names_a_symbol(self):
        self.assertEqual(self.ask(b'R'), b'CW')
        self.c.reset()
        self.c.run_ms(1)
        self.assertEqual([r.cause for r in self.c.resets], ['SYSRESETREQ', 'NRST'])
        self.c.send(1, b'U')
        self.assertIn('<Reset', self.fails('fault', self.c.run_ms, 5).message)


if __name__ == '__main__':
    unittest.main()
