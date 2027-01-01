"""Client of the co-simulation protocol (docs/COSIM.md): an emulated board in the hands of a Python harness.

Standard library only. One `Cosim` is one emulator process and one board:

    with Cosim('target/release/cortexsim-cosim') as mcu:
        mcu.open('synthetic', [elf('probe-cosim')])
        mcu.run_ms(20)
        answer = mcu.take(1)
        mcu.send(1, b'hello')

`cortexsim-cosim` serves a test board; a program with boards of its own serves the same protocol.

Every refusal and every stop of the core raises `CosimError`; nothing is dropped in silence. What the
MCU sent before a stop is kept and can still be taken.
"""
import collections
import json
import os
import socket
import subprocess

PROTOCOL = 1


class CosimError(Exception):
    """`kind`: `request` (the call is wrong), `state` (not now), `load`, `strict` (an access no model covers), `fault`
    (an instruction the core cannot execute), `stop`, `internal`, or `closed` (the emulator is gone). `detail` is the
    reply's whole `error`."""

    def __init__(self, kind, message, detail=None):
        super().__init__('%s: %s' % (kind, message))
        self.kind = kind
        self.message = message
        self.detail = detail or {}


Reset = collections.namedtuple('Reset', 'ns cause')
Trap = collections.namedtuple('Trap', 'ns addr')


def elf(path):
    """A part of an image: the load segments of an ELF file."""
    return {'elf': os.path.abspath(path)}


def binary(path, at):
    """A part of an image: a file, at an address (a whole flash image: 0x08000000)."""
    return {'bin': os.path.abspath(path), 'at': at}


def data(content, at):
    """A part of an image: these bytes, at an address."""
    return {'hex': bytes(content).hex(), 'at': at}


class Cosim:
    """`command`: the path of the server (`cortexsim-cosim` or one of your own), or a list with arguments. `address`: instead, the (host, port) of one
    started with `--tcp`."""

    def __init__(self, command=None, address=None):
        if (command is None) == (address is None):
            raise ValueError('give a command or an address')
        self._process = self._socket = None
        if address is not None:
            self._socket = socket.create_connection(address)
            self._socket.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            self._out = self._socket.makefile('wb')
            self._in = self._socket.makefile('rb')
        else:
            command = [command] if isinstance(command, (str, os.PathLike)) else list(command)
            self._process = subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE)
            self._out, self._in = self._process.stdin, self._process.stdout
        self._id = 0
        self.now_ns = 0
        self.halted = False
        self.link_uart = None
        self.board = {}
        self.resets = []       # every reset so far, as Reset
        self.traps = []        # every trap that went off, as Trap
        self.strict = []       # accesses no model covers, with stop_on_strict=False
        self._sent = {}
        try:
            self.server = self.call('hello')
            if self.server['protocol'] != PROTOCOL:
                raise CosimError('state', 'the emulator speaks protocol %s, this client %d' % (
                    self.server['protocol'], PROTOCOL))
        except BaseException:
            self.close()
            raise

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()

    def close(self):
        """Ends the emulator. Safe to call twice."""
        for stream in (self._out, self._in):
            try:
                stream.close()
            except OSError:
                pass
        if self._socket is not None:
            self._socket.close()
        if self._process is not None:
            try:
                self._process.wait(timeout=10)
            except subprocess.TimeoutExpired:
                self._process.kill()
                self._process.wait()

    # ------------------------------------------------------------------ requests
    def call(self, op, **fields):
        """One request; returns the reply's fields. The named methods below are this with the right fields."""
        self._id += 1
        request = {'id': self._id, 'op': op}
        request.update((k, v) for k, v in fields.items() if v is not None)
        try:
            self._out.write(json.dumps(request).encode('ascii') + b'\n')
            self._out.flush()
            line = self._in.readline()
        except (OSError, ValueError) as error:
            raise CosimError('closed', 'no emulator to talk to: %s' % error) from error
        if not line.endswith(b'\n'):
            raise CosimError('closed', 'the emulator ended without a reply to %s' % op)
        reply = json.loads(line)
        if reply.get('id') != self._id:
            raise CosimError('internal', 'reply %r to request %d' % (reply.get('id'), self._id))
        self._note(reply)
        if not reply['ok']:
            error = reply['error']
            raise CosimError(error['kind'], error['message'], error)
        return reply

    def _note(self, reply):
        if 'uart' not in reply:
            return
        self.now_ns = reply['now_ns']
        self.halted = reply['halted']
        for uart, sent in reply['uart'].items():
            content = bytes.fromhex(sent['hex'])
            self._sent.setdefault(int(uart), []).extend(zip(sent['ns'], content))
        self.resets += [Reset(r['ns'], r['cause']) for r in reply['resets']]
        self.traps += [Trap(t['ns'], int(t['addr'], 16)) for t in reply['traps']]
        self.strict += reply.get('strict', [])

    # ------------------------------------------------------------------ the unit
    def open(self, board, image, start=None, after_reset=None, eeprom=None, rx_fifo=None, stop_on_strict=None):
        """Puts `image` (a list of `elf`, `binary` and `data`) on a new board and holds it at power-on, at time 0."""
        self.board = self.call('open', board=board, image=image, start=start, after_reset=after_reset,
                               eeprom=None if eeprom is None else bytes(eeprom).hex(), rx_fifo=rx_fifo,
                               stop_on_strict=stop_on_strict)
        self.link_uart = self.board['link_uart']
        self.now_ns = 0
        self.halted = False
        self.resets, self.traps, self.strict, self._sent = [], [], [], {}
        return self.board

    @property
    def now_ms(self):
        return self.now_ns / 1e6

    def run_ns(self, ns):
        """Advances virtual time by exactly this much."""
        self.call('run', ns=ns)

    def run_us(self, us):
        self.call('run', us=us)

    def run_ms(self, ms):
        self.call('run', ms=ms)

    def run_until_ns(self, ns):
        self.call('run', until_ns=ns)

    # ------------------------------------------------------------------ serial lines
    def send(self, uart, content, at_ns=None):
        """Bytes for the MCU's USART `uart`, back to back at the line's rate, from now or from `at_ns`."""
        self.call('send', uart=uart, hex=bytes(content).hex(), at_ns=at_ns)

    def take(self, uart):
        """What USART `uart` has sent since the last call."""
        return bytes(b for _, b in self.take_stamped(uart))

    def take_stamped(self, uart):
        """The same as a list of (virtual ns at which the byte ended, byte)."""
        return self._sent.pop(uart, [])

    # ------------------------------------------------------------------ memory and registers
    def read(self, addr, length):
        """Flash or RAM."""
        content = bytearray()
        while len(content) < length:
            part = min(1 << 20, length - len(content))
            content += bytes.fromhex(self.call('read', addr=addr + len(content), len=part)['hex'])
        return bytes(content)

    def write(self, addr, content):
        """Flash (as a programmer does: any value, no erase) or RAM."""
        self.call('write', addr=addr, hex=bytes(content).hex())

    def byte(self, addr):
        return self.read(addr, 1)[0]

    def word(self, addr):
        """A word of memory, or a register."""
        if addr >= 0x40000000:
            return self.reg_read(addr)
        return int.from_bytes(self.read(addr, 4), 'little')

    def reg_read(self, addr, size=4):
        return self.call('reg_read', addr=addr, size=size)['value']

    def reg_write(self, addr, value, size=4):
        self.call('reg_write', addr=addr, value=value, size=size)

    def regs(self):
        """r0 to r15 of the core."""
        return [int(v, 16) for v in self.call('regs')['r']]

    # ------------------------------------------------------------------ power, resets, traps
    def reset(self):
        """The NRST pin."""
        self.call('reset')

    def power_cut(self):
        """The supply goes and returns: flash and EEPROM keep what they hold, RAM reads 0."""
        self.call('power_cut')

    def trap(self, addr, length=1):
        """Holds the core at its first write to these bytes; one shot. See `traps`."""
        self.call('trap', addr=addr, len=length)

    def release(self):
        """Lets a held core go on."""
        self.call('release')

    # ------------------------------------------------------------------ the board
    def set(self, name, value):
        """A key, contact or sensor value: `board['inputs']` has the names."""
        self.call('set', name=name, value=value)

    def get(self):
        """What the board's devices and outputs do: a value by name."""
        return self.call('get')['values']

    def status(self):
        return self.call('status')

    def eeprom_read(self, addr, length=1):
        return bytes.fromhex(self.call('eeprom_read', addr=addr, len=length)['hex'])

    def eeprom_write(self, addr, content):
        self.call('eeprom_write', addr=addr, hex=bytes(content).hex())

    def eeprom_blank(self):
        self.call('eeprom_blank')

    def eeprom_counts(self):
        return {k: v for k, v in self.call('eeprom_counts').items() if k not in ('id', 'ok')}
