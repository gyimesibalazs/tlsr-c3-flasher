import sys, os, zlib, random, io, contextlib
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
import tlsr_c3 as T

class Clock:
    """Stands in for the time module in tlsr_c3: the model's read timeouts run on it. An empty read of the port
    takes its 0.1 s."""
    def __init__(self): self.now = 0.0
    def time(self): return self.now
    def sleep(self, s): self.now += s

clock = Clock(); T.time = clock


class Interrupt:
    """A port whose write raises KeyboardInterrupt once: after `frames` whole frames of the write stream, with
    `part` bytes of the next one sent."""
    def __init__(self, c3, frames, part):
        self.c3, self.frames, self.part = c3, frames, part
    def __getattr__(self, name): return getattr(self.c3, name)
    def write(self, b):
        if self.c3.state not in (None, 'drain') and self.frames is not None:
            if self.frames == 0:
                self.frames = None; self.c3.write(b[:self.part]); raise KeyboardInterrupt
            self.frames -= 1
        self.c3.write(b)


class FakeC3:
    """Byte-level model of the firmware's XR / XW handling. In a write stream every byte from the host is frame
    data; a frame that does not come within the read timeout, a bad length or a bad CRC ends the stream: input is
    dropped until the line has been quiet, then the error frame is sent. Outside a stream it takes command lines
    (the ones spi_main uses, with a small SPI flash behind them)."""
    TIMEOUT, QUIET = 1.0, 0.3
    def __init__(self, mem, fail_at=None, busy=0.0, answers=None):
        self.mem, self.fail_at, self.busy, self.answers = mem, fail_at, busy, answers or {}
        self.inb, self.out = bytearray(), bytearray()
        self.state = None; self.max_ahead = 0; self.writes = []; self.dropped = 0
        self.lines = []; self.why = b''; self.last = 0.0; self.busy_until = 0.0
    in_waiting = property(lambda self: len(self.out))
    def flush(self): pass
    def reset_input_buffer(self): self.out.clear()
    def read(self, n):
        if not self.out: clock.sleep(0.1)
        self.pump()
        d = bytes(self.out[:n]); del self.out[:n]; return d
    def write(self, b):
        self.pump()                                     # what was due before these bytes came
        if self.state == 'drain': self.dropped += len(b); self.last = clock.now; return
        self.inb += b; self.last = clock.now; self.pump()
    def frame(self, t, d=b''):
        self.out += t + len(d).to_bytes(2, 'little') + d + (zlib.crc32(d).to_bytes(4, 'little') if t == b'D' else b'')
    def fail(self, why):
        self.dropped += len(self.inb); self.inb.clear(); self.state = 'drain'; self.why = why; self.last = clock.now
    def command(self, line):
        self.lines.append(line); a = line.split()
        if line in self.answers: self.out += self.answers[line] + b'\n'; return
        if a[0] == 'XR':
            addr, n = int(a[2]), int(a[3]); self.out += b'OK %d\n' % n
            while n:
                k = min(4096, n); self.frame(b'D', bytes(self.mem[addr:addr + k])); addr += k; n -= k
            self.out += b'Z\x00\x00'                       # as x_frame sends it: type, length
        elif a[0] == 'XW':
            self.state = [int(a[2]), int(a[3]), int(a[4]), a[5] == '1', 0]; self.out += b'OK\n'; self.last = clock.now
        elif a[0] == 'V': self.out += b'OK C3 0.99 mode=uart\n'      # the settings in it change
        elif a[0] == 'SPI': self.out += b'OK\n' if a[1] == '0' else b'OK 4000\n'
        elif a[0] == 'PJ': self.out += b'OK c22014\n'
        elif a[0] == 'PT': self.out += b'OK ' + b'00' * int(a[2]) + b'\n' if int(a[2]) else b'OK\n'
        elif a[0] == 'PC': self.out += b'OK %08x\n' % zlib.crc32(self.mem[int(a[1]):int(a[1]) + int(a[2])])
        elif a[0] == 'PE': self.mem[int(a[1]):int(a[1]) + 4096] = b'\xff' * 4096; self.out += b'OK\n'
        else: self.out += b'OK\n'
    def pump(self):
        while True:
            if self.state == 'drain':
                if clock.now - self.last < self.QUIET: return
                self.state = None; self.out += b'E' + len(self.why).to_bytes(2, 'little') + self.why
            elif self.state is None:
                if b'\n' not in self.inb: return
                line, _, rest = bytes(self.inb).partition(b'\n'); self.inb = bytearray(rest)
                if line.strip(): self.command(line.decode())
            else:
                addr, left, unit, skip, nframe = self.state
                if clock.now < self.busy_until: return             # still writing the frame before
                self.max_ahead = max(self.max_ahead, len(self.inb))
                n = self.inb[0] | self.inb[1] << 8 if len(self.inb) >= 2 else 0
                if len(self.inb) >= 2 and not 1 <= n <= min(4096, left): self.fail(b'frame length'); continue
                if len(self.inb) < 2 or len(self.inb) < n + 6:
                    if clock.now - max(self.last, self.busy_until) < self.TIMEOUT: return
                    self.fail(b'frame data timeout' if len(self.inb) >= 2 else b'frame header timeout'); continue
                data = bytes(self.inb[2:2 + n]); crc = int.from_bytes(self.inb[2 + n:6 + n], 'little'); del self.inb[:6 + n]
                if crc != zlib.crc32(data): self.fail(b'frame CRC'); continue
                if nframe == self.fail_at: self.fail(b'failed'); continue
                pos = 0
                while pos < n:
                    a = addr + pos; k = min(n - pos, unit - a % unit)
                    assert k > 0 and (a % unit) + k <= unit
                    part = data[pos:pos + k]
                    if not (skip and part.count(0xff) == k):
                        self.mem[a:a + k] = part; self.writes.append((a, k))
                    pos += k
                self.state = [addr + n, left - n, unit, skip, nframe + 1]
                self.busy_until = clock.now + self.busy
                self.out += b'K'
                if left - n == 0: self.state = None

def flasher(c3):
    f = object.__new__(T.Flasher); f.rxbuf = b''; f.ser = c3; f.version = 'C3 0.99 mode=rmt'; return f

mem = bytearray(os.urandom(1 << 20)); c3 = FakeC3(mem); f = flasher(c3)
assert f.stream_read('P', 0x1234, 50000, progress=False) == bytes(mem[0x1234:0x1234 + 50000])
data = os.urandom(30000) + b'\xff' * 9000 + os.urandom(777)
mem2 = bytearray(b'\xee' * (1 << 20)); c3 = FakeC3(mem2); f = flasher(c3)
f.stream_write('S', 0x10f00, data, unit=512, skip=True, progress=False)
ff = [i for i in range(len(data)) if mem2[0x10f00 + i] != data[i]]
# skipped blank 512-unit parts keep the old 0xee bytes; everything else must match
assert all(data[i] == 0xff for i in ff), 'non-blank mismatch'
assert c3.max_ahead <= 3 * (4096 + 6), c3.max_ahead
print('frames ahead max bytes:', c3.max_ahead, ' writes:', len(c3.writes))
c3 = FakeC3(bytearray(1 << 20), fail_at=2); f = flasher(c3)
try: f.stream_write('P', 0, os.urandom(40000), progress=False); raise AssertionError('no error')
except T.FlasherError as e: print('error reported:', e, '| dropped bytes sent ahead:', c3.dropped)
assert c3.state is None and not c3.inb and f.stream is None
# nothing may be left over after a read stream: the next command must get its own answer
f = flasher(FakeC3(bytearray(8192))); f.stream_read('P', 0, 8192, progress=False)
assert f.rxbuf == b'' and f.ser.out == b'', (f.rxbuf, f.ser.out)
assert f.cmd('V') == 'C3 0.99 mode=uart'

# Ctrl-C in the middle of a write stream: spi_main must still get its closing commands through. The flasher takes
# everything as frame data until its read timeout has passed and drops its input until the line is quiet, so
# commands sent too early are lost and the target stays in reset with its power on.
import types
image = random.Random(1).randbytes(40000)
os.chdir(__import__('tempfile').mkdtemp())
open('img.bin', 'wb').write(image)
spi_args = types.SimpleNamespace(spi_khz=4000, op='wf', unprotect=False, power=True, address=0, size=0,
                                 filename='img.bin', twice=False, no_erase=False, no_verify=False)
closing = ['PWR 0', 'PWR z', 'SPI 0']
for frames, part, busy in [(0, 0, 0), (1, 0, 0), (2, 100, 0), (4, 1, 0), (3, 4102, 0), (2, 0, 2.5), (5, 0, 0.5)]:
    c3 = FakeC3(bytearray(b'\xff' * (1 << 20)), busy=busy); f = flasher(Interrupt(c3, frames, part))
    try:
        with contextlib.redirect_stdout(io.StringIO()): T.spi_main(f, spi_args)
        raise AssertionError('not interrupted')
    except KeyboardInterrupt: pass
    assert c3.lines[-3:] == closing and c3.state is None and not c3.inb, (frames, part, busy, c3.lines[-4:], c3.state)
    assert f.cmd('V') == 'C3 0.99 mode=uart' and f.stream is None
print('interrupted write stream: the closing commands arrive')
# an error frame the host has read ends the stream: no waiting at the end then, and none after a normal end
c3 = FakeC3(bytearray(b'\xff' * (1 << 20)), fail_at=2); f = flasher(c3)
try:
    with contextlib.redirect_stdout(io.StringIO()): T.spi_main(f, spi_args)
    raise AssertionError('no error')
except T.FlasherError: pass
t0 = clock.now; f.abort_stream(); assert clock.now - t0 < 0.5 and c3.lines[-3:] == closing, c3.lines[-3:]
# a refused stream command is not an open stream
c3 = FakeC3(bytearray(4096), answers={'XR P 0 16': b'ERR not in SPI mode'}); f = flasher(c3)
try: f.stream_read('P', 0, 16, progress=False); raise AssertionError('no error')
except T.FlasherError: assert f.stream is None
# a read stream whose end the host did not read (here: an answer that is no stream) counts as open until aborted
c3 = FakeC3(bytearray(4096), answers={'XR P 0 16': b'OK 16\nD'}); f = flasher(c3)
try: f.stream_read('P', 0, 16, progress=False); raise AssertionError('no error')
except T.FlasherError: assert f.stream == 'R'
f.abort_stream(); assert f.stream is None and f.cmd('V') == 'C3 0.99 mode=uart'

class Late:
    """A port on which the model's bytes arrive `delay` after the bytes that caused them."""
    def __init__(self, c3, delay): self.c3, self.delay, self.queue, self.out = c3, delay, [], bytearray()
    def move(self):
        self.c3.pump()
        if self.c3.out: self.queue.append((clock.now + self.delay, bytes(self.c3.out))); self.c3.out.clear()
        while self.queue and self.queue[0][0] <= clock.now: self.out += self.queue.pop(0)[1]
    in_waiting = property(lambda self: (self.move(), len(self.out))[1])
    def flush(self): pass
    def reset_input_buffer(self): self.out.clear()
    def write(self, b): self.c3.write(b); self.move()
    def read(self, n):
        self.move()
        if not self.out: clock.sleep(0.1); self.move()
        d = bytes(self.out[:n]); del self.out[:n]; return d

# Ctrl-C in a read stream leaves flash data in the buffer; data that looks like an error frame is not the end of
# the stream: what the flasher sends at the end must not be taken for the answer of the next command
c3 = FakeC3(bytearray(4096), answers={'V': b'E\x13\x00aborted by the host' + b'OK C3 0.99 mode=uart'})
f = flasher(Late(c3, 0.5)); f.stream = 'R'; f.rxbuf = b'E\x02\x00ab' + bytes(50)
f.abort_stream(); del c3.answers['V']
assert f.stream is None and f.cmd('V') == 'C3 0.99 mode=uart'

class InterruptAnswer:
    """A port whose first read after the XW line raises KeyboardInterrupt: the answer to XW stays unread."""
    def __init__(self, c3): self.c3, self.armed = c3, False
    def __getattr__(self, name): return getattr(self.c3, name)
    def write(self, b):
        self.c3.write(b)
        if b.startswith(b'XW'): self.armed = True
    def read(self, n):
        if self.armed: self.armed = False; raise KeyboardInterrupt
        return self.c3.read(n)

# Ctrl-C while the answer to XW is awaited: the unread answer line ahead of the error frame must not hide the frame
c3 = FakeC3(bytearray(1 << 16)); f = flasher(InterruptAnswer(c3))
try: f.stream_write('P', 0, bytes(4096), progress=False); raise AssertionError('not interrupted')
except KeyboardInterrupt: assert f.stream == 'W'
t0 = clock.now
with contextlib.redirect_stdout(io.StringIO()): f.abort_stream()
assert clock.now - t0 < 4 * FakeC3.QUIET and c3.state is None, (clock.now - t0, c3.state)
assert f.cmd('V') == 'C3 0.99 mode=uart'
print('STREAM OK')
