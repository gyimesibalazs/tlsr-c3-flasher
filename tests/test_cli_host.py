"""Host logic of tlsr_c3.py that needs no simulator, against small fakes of the flasher: SWD identification and its
guards (a word of 0xFFFFFFFF, an unreadable flash size, checks that must come before an erase, the flash base and
size 0 of rf, --no-erase where the chip's ROM erases), rf of size 0 in Telink mode, the verify fall-back of the
BK72xx and LN882H paths from an address inside a sector, UF2 partition indexes, the exit code of bridge-exit.

    python3 tests/test_cli_host.py
"""
import base64
import contextlib
import io
import os
import sys
import tempfile
import types
import zlib

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
import tlsr_c3 as T

tmp = tempfile.mkdtemp()


class FakeSwd:
    """Answers the SWD commands from a table of memory words; an address that is not in it faults."""
    def __init__(self, words, multidrop=False):
        self.words, self.multidrop = words, multidrop
        self.log = []
        self.version = 'tlsr-c3 0.31'
        self.last_rate = 1e5

    def cmd(self, text, timeout=5):
        self.log.append(text)
        a = text.split()
        if a[0] == 'SC':
            if self.multidrop != (len(a) > 1):
                raise T.FlasherError('SC -> ERR swd no answer')
            return '0bc11477'
        if a[0] == 'SAR':
            if a[1] != '0':
                raise T.FlasherError('SAR -> ERR swd fault')
            return '04770031'
        if a[0] == 'SM':
            addr = int(a[2])
            if addr not in self.words:
                raise T.FlasherError('SM -> ERR swd fault')
            data = self.words[addr].to_bytes(4, 'little')
            return '*' if data == b'\xff' * 4 else base64.b64encode(data).decode()   # as the firmware's reply_b64
        return '0' if a[0] == 'SCALL' else ''

    def activate(self, tact_ms):
        return 'ok'

    def stream_read(self, src, addr, size, label='Read', progress=True):
        self.log.append('XR %s 0x%08x %d' % (src, addr, size))
        return bytes(size)

    def read_flash(self, addr, size, progress=True):
        return self.stream_read('F', addr, size)

    def stream_write(self, dst, addr, data, unit=256, skip=True, label='Write', progress=True, window=3):
        self.log.append('XW %s 0x%08x %d' % (dst, addr, len(data)))

    def abort_stream(self):
        pass

    def sent(self, *names):
        return [x for x in self.log if x.split()[0] in names]


def quiet(fn, *a, **k):
    with contextlib.redirect_stdout(io.StringIO()):
        return fn(*a, **k)


def expect_error(fn, *words):
    try:
        quiet(fn)
    except T.FlasherError as e:
        for w in words:
            assert w in str(e), 'expected %r in: %s' % (w, e)
        return str(e)
    raise AssertionError('no error')


def cli(fake, *argv):
    """main() with the fake as the flasher: (exit code, output)."""
    saved, T.Flasher = T.Flasher, lambda port, key=None: fake
    argv_saved, sys.argv = sys.argv, ['tlsr_c3.py'] + list(argv)
    buf = io.StringIO()
    try:
        with contextlib.redirect_stdout(buf):
            T.main()
        code = 0
    except SystemExit as e:
        code = e.code
    finally:
        T.Flasher, sys.argv = saved, argv_saved
    return code, buf.getvalue()


M0, M4, M33 = 0x410CC601, 0x410FC241, 0x410FD214
STM32G4 = {T.CPUID: M4, T.DHCSR: 0, 0xE0042000: 0x20036469, 0x40022020: 0xFFEFF8AA}       # G47x, DBANK set
STM32U5 = {T.CPUID: M33, T.DHCSR: 0, 0xE0044000: 0x10016482, 0x40022040: 0x000000AA}
STM32L0 = {T.CPUID: M0, T.DHCSR: 0, 0x40015800: 0x10006457}
RP2040 = {T.CPUID: M0, T.DHCSR: 0, T.RP2040_CHIP_ID: 0x10002927}

# ---- a word that reads 0xFFFFFFFF: the flasher answers "*" for data that is all 0xff
f = FakeSwd({0x100: 0xFFFFFFFF, 0x104: 0x12345678})
assert T.swd_word(f, 0x100) == 0xFFFFFFFF and T.swd_word(f, 0x104) == 0x12345678
f.cmd = lambda text, timeout=5: 'AAA='
expect_error(lambda: T.swd_word(f, 0x100), 'bad answer')
print('a word of 0xFFFFFFFF: ok')

# ---- STM32 with a flash size register that faults or is erased: identified, no flash routine where the second
#      bank starts at half the (unknown) size; with the size known the bank is placed
for words, reg in ((STM32U5, 0x0BFA07A0), (STM32G4, 0x1FFF75E0)):
    for size_word in (None, 0xFFFFFFFF):
        w = dict(words)
        if size_word is not None:
            w[reg] = size_word
        t = quiet(T.swd_info, FakeSwd(w))
        assert t.name.startswith('STM32') and t.flash is None and t.family is None, (t.name, t.flash, t.family)
    t = quiet(T.swd_info, FakeSwd({**words, reg: 512}))
    assert t.flash == 512 * 1024 and t.family in ('stm32u5', 'stm32v2') and t.sfam_args.endswith(' %d' % 0x08040000)
print('STM32 with an unreadable flash size: ok')

# ---- ea on a family that is erased unit by unit needs the size: an error, not a traceback
code, text = cli(FakeSwd(STM32L0), '--swd', 'ea')
assert code == 1 and 'flash size is not known' in text, (code, text)
print('ea without a known flash size: ok')

# ---- STM32 U5: an address that is no multiple of 16 is refused before anything is erased
f = FakeSwd({**STM32U5, 0x0BFA07A0: 2048})
t = quiet(T.swd_info, f)
assert t.family == 'stm32u5'
f.log.clear()
expect_error(lambda: T.swd_write(f, t, 0x08002008, bytes(64)), 'multiple of 16')
assert not f.sent('SFAM', 'SHALT', 'SFE', 'XW'), f.log
quiet(T.swd_write, f, t, 0x08002000, bytes(72))
assert f.sent('SFE') == ['SFE %d' % 0x08002000] and f.sent('XW') == ['XW S 0x08002000 80'], f.log   # padded to 16
print('STM32 U5 alignment checked before the erase: ok')

# ---- RP2040 and TI are written by ROM routines that erase: --no-erase is refused before anything is sent
f = FakeSwd(RP2040, multidrop=True)
t = quiet(T.swd_info, f)
assert t.rp2040 and t.base == 0x10000000
for target in (t, T.SwdTarget('CC2652', 0x58000, 0x2000, 'ti', ti=True)):
    f.log.clear()
    expect_error(lambda: T.swd_write(f, target, 0, bytes(4096), erase=False), '--no-erase')
    assert not f.log, f.log
print('--no-erase refused on RP2040 and TI: ok')

# ---- rf: addresses below the flash base are taken from the base, as wf and es do; size 0 reads to the end of
#      the flash where its size is known and is refused elsewhere
out = os.path.join(tmp, 'rf.bin')
f = FakeSwd(RP2040, multidrop=True)
a = types.SimpleNamespace(address=0, size=0x400, filename=out, twice=False)
quiet(T.swd_rf, f, a)
assert f.sent('XR') == ['XR S 0x10000000 1024'] and os.path.getsize(out) == 1024, f.log
os.remove(out)
f = FakeSwd(RP2040, multidrop=True)
expect_error(lambda: T.swd_rf(f, types.SimpleNamespace(address=0, size=0, filename=out, twice=False)), 'give the size')
assert not f.sent('XR') and not os.path.exists(out)
f = FakeSwd({**STM32U5, 0x0BFA07A0: 512})
quiet(T.swd_rf, f, types.SimpleNamespace(address=0x1000, size=0, filename=out, twice=False))
assert f.sent('XR') == ['XR S 0x08001000 %d' % (512 * 1024 - 0x1000)], f.log
f = FakeSwd({**STM32U5, 0x0BFA07A0: 512})
expect_error(lambda: T.swd_rf(f, types.SimpleNamespace(address=0x20000000, size=0, filename=out, twice=False)),
             'give the size')
code, text = cli(FakeSwd(RP2040, multidrop=True), '--swd', 'rf', '0', '0x100', out)
assert code == 0 and 'Read 0x10000000..0x10000100' in text, (code, text)
print('SWD rf: flash base and size 0: ok')

# ---- Telink rf of size 0: to the end of the flash, from the size byte of its id
f = FakeSwd({})
answers = {'FJ': 'c86013'}
plain = f.cmd
f.cmd = lambda text, timeout=5: answers.get(text) or plain(text)
os.remove(out)
code, text = cli(f, 'rf', '0x1000', '0', out)
assert code == 0 and f.sent('XR') == ['XR F 0x00001000 %d' % (0x80000 - 0x1000)], (code, text, f.log)
assert os.path.getsize(out) == 0x80000 - 0x1000
os.remove(out)
answers['FJ'] = 'ffffff'
f.log.clear()
code, text = cli(f, 'rf', '0', '0', out)
assert code == 1 and 'give the size' in text and not f.sent('XR') and not os.path.exists(out), (code, text)
print('Telink rf of size 0: ok')

# ---- verify from an address inside a sector: when the CRC of the whole range differs, every byte is covered by
#      the search for the bad part, and its address is the one reported
addr, image = 0x11800, bytes(range(256)) * 0x30
flash = bytearray(0x11800) + bytearray(image)
flash[0x12400] ^= 1                                         # behind the first sector boundary
saved = T.bk_crc, T.lno_crc
T.bk_crc = lambda f, t, a, n: zlib.crc32(flash[a:a + n])
T.lno_crc = lambda link, a, n: zlib.crc32(flash[a:a + n])
try:
    assert T.bk_verify(None, None, addr, image) == 0x12000
    assert T.lno_verify(None, addr, image) == 0x12000
    flash[0x12400] ^= 1
    assert T.bk_verify(None, None, addr, image) is None and T.lno_verify(None, addr, image) is None
finally:
    T.bk_crc, T.lno_crc = saved
print('verify from an address inside a sector: ok')


# ---- UF2: a partition index is one hex digit (1..15)
def uf2(index_digits, names, data=b'\xa5' * 64, addr=0x40):
    def tag(t, v):
        out = bytes([4 + len(v)]) + t.to_bytes(3, 'little') + v
        return out + b'\0' * (-len(out) % 4)

    def block(seq, total, flags, at, body, tags):
        b = (0x0A324655).to_bytes(4, 'little') + (0x9E5D5157).to_bytes(4, 'little')
        for v in (flags, at, len(body), seq, total, 0x7B3EF230):
            b += v.to_bytes(4, 'little')
        b += body + tags
        return b + b'\0' * (508 - len(b)) + (0x0AB16F30).to_bytes(4, 'little')

    pt = b''.join((0x45503130).to_bytes(4, 'little') + n.encode().ljust(16, b'\0') + b'flash0'.ljust(16, b'\0') +
                  (0x10000 * k).to_bytes(4, 'little') + (0x10000).to_bytes(4, 'little') + b'\0' * 4
                  for k, n in ((k, 'p%d' % k) for k in (2, 10)))      # the table of the file: two of the names
    info = bytes.fromhex(index_digits) + b'\0'.join(n.encode() for n in names) + b'\0'
    return block(0, 2, 0xA000, 0, b'', tag(0x8288ED, pt) + tag(0x6C8492, b'\x02')) + \
        block(1, 2, 0xA000, addr, data, tag(0xC0EE0C, info))


names = ['p%d' % k for k in range(1, 13)]
assert quiet(T.uf2_parts, uf2('000a00', names), 'BK7231N') == [(0x10000 * 10 + 0x40, b'\xa5' * 64)]
assert quiet(T.uf2_parts, uf2('000200', names), 'BK7231N') == [(0x10000 * 2 + 0x40, b'\xa5' * 64)]
expect_error(lambda: T.uf2_parts(uf2('000c00', names[:3]), 'BK7231N'), 'partition 12 of 3')
print('UF2 partition indexes above 9: ok')

# ---- bridge-exit: exit code 1 when nothing answered that it closed
saved = T.bridge_exit
try:
    T.bridge_exit = lambda port, key=None: 'OK bridge closed'
    assert cli(None, 'bridge-exit') == (0, 'OK bridge closed\n')
    for answer in ('', 'some text of the target'):
        T.bridge_exit = lambda port, key=None: answer
        code, text = cli(None, 'bridge-exit')
        assert code == 1 and (answer or 'no answer') in text, (code, text)
finally:
    T.bridge_exit = saved
print('bridge-exit exit code: ok')
print('all host command tests passed')
