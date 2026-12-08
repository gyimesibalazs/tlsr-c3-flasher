"""LN882H mode with our RAM loader (loaders/ln882h, --ln-loader own, the default).

1. The build: the loader embedded in tlsr_c3.py equals a fresh build (needs PlatformIO's Arm toolchain, skipped with
   a message without it); its boot header is complete, also by the ROM model's own reading of the header rules
   (ln_sim.rom_accepts, which shares no code with build.py and refuses an image with any header field or the body
   changed); build.py's header code reproduces the header of Lightning's loader binary when that is at hand
   ($LN882H_RAMCODE, ln882h_ramcode.bin next to tlsr_c3.py, or ltchiptool's).
2. The loader's protocol and flash logic (loader.c, flash.c built natively against tests/ln_loader_sim/fake_hal.c and
   the SPI NOR model of ln_nor_model.py) driven by tlsr_c3.py's real --ln code through the model of the bridge and
   the ROM in ln_sim.py: info, rf (a range, the whole flash, --twice), wf with an unaligned start and end (what is
   around it kept), the same image again (nothing erased or written), blank sectors (not erased), --no-erase, data
   with a "baudrate" line, es, ea, a protected flash (cleared, QE kept; refused for an unknown flash), a damaged
   frame in each direction, a lost answer, a request that lost its first or last byte, the speed fallback, a flash
   that does not answer, a flash that fails in each way the loader has an error code for (the host's message), a
   loader that does not start, an image the ROM refuses, --run.
3. Frames sent straight to the native loader: bad CRC, bad escape, a raw CR in a frame, unknown command, an answer
   frame and a request with a status (not executed; its own output echoed does not keep it answering), a range
   beyond the flash, an unaligned erase, an erase of several units (64 k blocks and 4 k sectors), every flash error
   with its detail and a working request after it, a write over data that is not erased, a repeated write, a
   "baudrate" line with a speed that is not taken, the speed bounds of loader and bridge being the same numbers; and
   the host's messages for a fault line, a restarted loader and a loader that does not answer after the load.

Random flash content and images come from ln_nor_model's generator (fixed seed, printed; $LN_TEST_SEED)."""
import hashlib, importlib.util, os, re, sys, tempfile, types, zlib
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import lnscan_model
from ln_sim import T, Sim, Nor, NativeLoader, flasher, check_violations, rom_accepts, rand_bytes, SEED, LOADER_DIR, ROOT

spec = importlib.util.spec_from_file_location('ln_build', os.path.join(LOADER_DIR, 'build.py'))
build = importlib.util.module_from_spec(spec)
spec.loader.exec_module(build)
tmp = tempfile.mkdtemp()
print('random data: seed %d ($LN_TEST_SEED)' % SEED)

# ---- 1. the build and the boot header
cc = build.compiler()
if cc:
    image, top = build.build(cc)
    assert image == T.LN_LOADER, 'tlsr_c3.py holds another build of the loader: run loaders/ln882h/build.py'
    print('build: the embedded loader equals a fresh build (%d bytes, RAM up to 0x%x)' % (len(image), top))
else:
    print('build: SKIPPED, arm-none-eabi-gcc not found (PlatformIO\'s toolchain or $LN882H_CC)')
h = build.header_fields(T.LN_LOADER)
assert h['load'] == 0x20000000 and h['vectors'] == 0x20000100 and h['crc_offset'] == 0x20 and h['crp'] == 0, h
assert h['length_ok'] and h['crc_ok'] and h['header_crc_ok'], h
assert build.fill_header(T.LN_LOADER) == T.LN_LOADER
assert not T.LN_BAUD_LINE.search(T.LN_LOADER)
# the ROM model's own header check: the image passes; any field or the body changed and it is refused for that
assert rom_accepts(T.LN_LOADER) is None, rom_accepts(T.LN_LOADER)
for pos, why in [(0x03, 'header CRC'), (0x05, 'header CRC'), (0x14, 'header CRC'), (0x09, 'header CRC'),
                 (0x0D, 'header CRC'), (0x30, 'image CRC'), (len(T.LN_LOADER) - 1, 'image CRC'),
                 (0x104, 'image CRC')]:
    broken = bytearray(T.LN_LOADER)
    broken[pos] ^= 0x10
    assert rom_accepts(bytes(broken)) == why, (hex(pos), rom_accepts(bytes(broken)))


def reheader(image, **fields):
    """The image with header fields changed and the header CRC made right again (build.py's field names)."""
    v = build.header_fields(image)
    v.update(fields)
    head = bytearray(build.HEADER.pack(v['load'], v['length'], v['crc_offset'], v['crc'], v['vectors'], v['crp'], 0))
    head[20:24] = zlib.crc32(bytes(head[:20])).to_bytes(4, 'little')
    return bytes(head) + image[24:]


assert rom_accepts(reheader(T.LN_LOADER)) is None
for fields, why in [(dict(load=0x20000100), 'load address'), (dict(length=h['length'] - 1), 'length'),
                    (dict(length=h['length'] + 1), 'length'), (dict(crc_offset=0x10), 'crc_offset'),
                    (dict(crc_offset=0x24), 'image CRC'), (dict(crc=h['crc'] ^ 1), 'image CRC'),
                    (dict(vectors=0x20000080), 'vector table address'),
                    (dict(vectors=0x20010000), 'vector table address'),
                    (dict(vectors=0x20000200), 'initial stack pointer')]:      # code where the table should be
    got = rom_accepts(reheader(T.LN_LOADER, **fields))
    assert got == why, (fields, got)
assert rom_accepts(T.LN_LOADER + b'\0') == 'length' and rom_accepts(T.LN_LOADER[:-1]) == 'length'
print('header: accepted by the ROM model\'s own check; refused with any field or the body changed')
vendor = None
for c in [os.environ.get('LN882H_RAMCODE', ''), os.path.join(ROOT, T.LN_RAMCODE_NAME)]:
    if c and os.path.isfile(c):
        vendor = open(c, 'rb').read()
        break
else:
    try:
        spec = importlib.util.find_spec('ltchiptool')
        c = spec and os.path.join(os.path.dirname(spec.origin), 'soc', 'ln882h', 'util', 'ramcode.bin')
        if c and os.path.isfile(c):
            vendor = open(c, 'rb').read()
    except (ImportError, ValueError):
        pass
if vendor and hashlib.sha256(vendor).hexdigest() == T.LN_RAMCODE_SHA256:
    v = build.header_fields(vendor)
    assert v['length_ok'] and v['crc_ok'] and v['header_crc_ok'], v
    blank = bytearray(vendor)
    blank[4:6] = b'\xff\xff'
    blank[8:12] = blank[20:24] = b'\xff' * 4
    assert build.fill_header(bytes(blank)) == vendor
    assert rom_accepts(vendor) is None, rom_accepts(vendor)           # the checker itself against Lightning's image
    print('header: our header code gives the vendor loader\'s header (length, both CRCs) from a blanked one')
else:
    print('header: vendor loader binary not at hand ($LN882H_RAMCODE): its header check SKIPPED; ours is complete')


# ---- 2. tlsr_c3.py --ln through the bridge model against the native loader
def args(op, **kw):
    a = types.SimpleNamespace(op=op, ln_baud=0, ln_loader='own', ln_ramcode='', ln_seconds=1, run=False, address=0,
                              size=0, filename='', twice=False, no_verify=False, no_erase=False, bk_sr=0)
    for k, v in kw.items():
        setattr(a, k, v)
    return a


def run(sim, a):
    T.ln_main(flasher(sim), a)
    check_violations(sim)
    assert sim.mode == 'cmd', 'the bridge was left open'


def fails(sim, a, text, nor_fault=False):
    """The command must fail with this text; nor_fault: the flash model may have been left in its fault."""
    try:
        T.ln_main(flasher(sim), a)
    except T.FlasherError as e:
        assert text in str(e), e
        assert sim.mode == 'cmd', 'the bridge was left open'
        if not nor_fault:
            check_violations(sim)
        return str(e)
    raise AssertionError('no error')


def image_file(data):
    fn = os.path.join(tmp, 'img.bin')
    with open(fn, 'wb') as fh:
        fh.write(data)
    return fn


sim = Sim()
run(sim, args('info'))
assert sim.log[0] == 'BRIDGE 115200 lo ln', sim.log
assert 'ymodem ram %d bytes' % len(T.LN_LOADER) in sim.log
assert sim.bridge_baud == sim.target_baud == 1000000 and 'own: baud 1000000' in sim.log
# start, banner drained, stage 2 drained, cache off, stage 3 drained, QSPI set-up: each stage out before it runs
assert sim.native.events[:6] == [0, 1, 1, 2, 1, 3], sim.native.events
print('info: ok')

sim = Sim()
out = os.path.join(tmp, 'part.bin')
run(sim, args('rf', address=0x1234, size=0x3456, filename=out, twice=True))
assert open(out, 'rb').read() == bytes(sim.flash[0x1234:0x1234 + 0x3456])
sim = Sim(nor=Nor(size=0x100000, jedec=0xEB6014))
run(sim, args('rf', filename=out))
assert open(out, 'rb').read() == bytes(sim.nor.mem)
print('rf: ok')

sim = Sim()
before = bytes(sim.nor.mem)
img = rand_bytes(0x12345)
run(sim, args('wf', address=0x10100, filename=image_file(img)))
end = 0x10100 + len(img)
assert bytes(sim.nor.mem[0x10100:end]) == img
assert bytes(sim.nor.mem[:0x10100]) == before[:0x10100] and bytes(sim.nor.mem[end:]) == before[end:]
assert sim.nor.counts['erase64k'] == 1 and sim.nor.counts['erase4k'] == 3, sim.nor.counts   # 0x20000 is whole
counts = dict(sim.nor.counts)
run(sim, args('wf', address=0x10100, filename=image_file(img)))
assert sim.nor.counts['program'] == counts['program'] and sim.nor.counts['erase4k'] == counts['erase4k'] and \
    sim.nor.counts['erase64k'] == counts['erase64k'], (counts, sim.nor.counts)
print('wf (unaligned, neighbours kept; the same image again: nothing erased or written): ok')

sim = Sim()
sim.nor.mem[0x40000:0x43000] = b'\xff' * 0x3000
img = rand_bytes(0x2000) + b'\xff' * 0x1000                          # the last sector stays blank
run(sim, args('wf', address=0x40000, filename=image_file(img)))
assert bytes(sim.nor.mem[0x40000:0x43000]) == img and sim.nor.counts['erase4k'] == 0, sim.nor.counts
sim.nor.mem[0x50000:0x51000] = b'\xff' * 0x1000
sim.nor.mem[0x50800] = 0x00
fails(sim, args('wf', address=0x50000, filename=image_file(b'\x5a' * 0x1000), no_erase=True), 'not erased')
run(sim, args('wf', address=0x50000, filename=image_file(b'\x5a' * 0x800), no_erase=True))
assert bytes(sim.nor.mem[0x50000:0x50800]) == b'\x5a' * 0x800
print('wf (blank sectors not erased, --no-erase): ok')

sim = Sim()
data = b'\x00' * 100 + b'\nbaudrate 9600\r\n' + b'\x0d\x0a\xc0\xc1\xdb' * 20 + b'\x00' * 100
run(sim, args('wf', address=0x20010, filename=image_file(data)))
assert bytes(sim.nor.mem[0x20010:0x20010 + len(data)]) == data and sim.bridge_baud == 1000000
print('data with a "baudrate" line and the frame bytes written (the frames cannot hold such a line): ok')

sim = Sim()
run(sim, args('es', address=0x5010, size=0x10))
assert all(b == 0xff for b in sim.nor.mem[0x5000:0x6000]) and sim.nor.counts['erase4k'] == 1
sim = Sim()
run(sim, args('ea'))
assert all(b == 0xff for b in sim.nor.mem) and sim.nor.counts['erase64k'] == 32
print('es, ea: ok')

# protected: BP bits and CMP set; a flash in the list is cleared with both status bytes, QE (0x0200) stays
sim = Sim(nor=Nor(sr=0x423C))
img = rand_bytes(0x1800)
run(sim, args('wf', address=0x3000, filename=image_file(img)))
assert bytes(sim.nor.mem[0x3000:0x4800]) == img and (sim.nor.sr1, sim.nor.sr2) == (0x00, 0x02), (sim.nor.sr1,
                                                                                                  sim.nor.sr2)
sim = Sim(nor=Nor(jedec=0x123415, sr=0x001C))
before = bytes(sim.nor.mem)
fails(sim, args('es', address=0, size=0x1000), 'not in the list')
assert bytes(sim.nor.mem) == before
sim = Sim(nor=Nor(jedec=0x123415, sr=0x001C))
run(sim, args('es', address=0, size=0x1000, bk_sr=1))
assert sim.nor.mem[:0x1000] == b'\xff' * 0x1000
print('protected flash (cleared, QE kept; unknown flash refused, then --bk-sr): ok')

# a damaged request and a damaged answer, also the answer of a write: sent again, the write not done twice
# frames of a write of 3 sectors at 0x7000: info, CRC of the range, 3 sector CRCs, 3 erases, 3 writes, the verify
for corrupt in [dict(corrupt_in=3), dict(corrupt_out=3), dict(corrupt_out=7), dict(corrupt_in=10),
                dict(corrupt_out=10)]:
    sim = Sim(**corrupt)
    img = rand_bytes(0x3000)
    run(sim, args('wf', address=0x7000, filename=image_file(img)))
    assert bytes(sim.nor.mem[0x7000:0xa000]) == img
    assert any(x.startswith('corrupted') for x in sim.log), corrupt
    assert sim.nor.counts['program'] == 48, sim.nor.counts
print('a damaged frame each way (recovered, nothing done twice): ok')

# an answer lost whole (of an erase, of a write), a request that lost its first or its last byte: the host sends the
# request again after its time-out (shortened here), an erase or write whose answer was lost is not done again
real_frame = T.LnLink._frame
T.LnLink._frame = lambda self, timeout: real_frame(self, min(timeout, 0.05))
try:
    for lost in [dict(drop_out=7), dict(drop_out=10), dict(drop_in_start=10), dict(drop_in_end=10),
                 dict(drop_in_end=6), dict(drop_in_start=2)]:
        sim = Sim(**lost)
        img = rand_bytes(0x3000)
        run(sim, args('wf', address=0x7000, filename=image_file(img)))
        assert bytes(sim.nor.mem[0x7000:0xa000]) == img
        assert any(x.startswith('dropped') for x in sim.log), lost
        assert sim.nor.counts['program'] == 48 and sim.nor.counts['erase4k'] == 3, (lost, sim.nor.counts)
finally:
    T.LnLink._frame = real_frame
print('a lost answer, a request without its first or last byte (sent again, nothing done twice): ok')

sim = Sim(fail_above=460800)
run(sim, args('info'))
assert sim.log.count('BRIDGE 115200 lo ln') == 2 and sim.target_baud == 460800, sim.log
print('fallback to 460800: ok')

sim = Sim(nor=Nor(jedec=0xFFFFFF))
run(sim, args('info'))
e = fails(sim, args('rf', filename=out), 'could not set up the flash')
assert 'stage 4, error 13' in e, e
print('no flash (init stops at stage 4, error 13): ok')

# a flash that fails: each of the loader's flash errors as the host reports it, nothing else changed
sim = Sim()
sim.nor.no_erase = True
before = bytes(sim.nor.mem)
e = fails(sim, args('es', address=0x5000, size=0x1000), 'is not blank after the erase of 0x005000..0x006000')
assert 'write protected?' in e and '(status 0200)' in e and bytes(sim.nor.mem) == before, e
sim = Sim()
sim.nor.no_program = True
sim.nor.mem[0x6000:0x7000] = b'\xff' * 0x1000
e = fails(sim, args('wf', address=0x6000, filename=image_file(rand_bytes(0x1000))), 'the write did not take at 0x006')
assert '(status 0200)' in e and sim.nor.mem[0x6000:0x7000] == b'\xff' * 0x1000, e
sim = Sim()
sim.nor.no_wel = True
before = bytes(sim.nor.mem)
e = fails(sim, args('es', address=0x5000, size=0x1000), 'error 10 (the flash did not set its write enable latch)')
assert 'detail 0x0' in e and bytes(sim.nor.mem) == before and sim.nor.counts['erase4k'] == 0, e
sim = Sim()
sim.nor.stuck_busy = True
e = fails(sim, args('es', address=0x5000, size=0x1000), 'error 11 (the flash stayed busy)', nor_fault=True)
assert 'detail 0x1' in e and sim.nor.counts['erase4k'] == 1, e
sim = Sim()
sim.spi_fail = 0x20
before = bytes(sim.nor.mem)
e = fails(sim, args('es', address=0x5000, size=0x1000), 'error 12 (the QSPI controller did not finish a transfer)')
assert 'detail 0x5000' in e and bytes(sim.nor.mem) == before, e
print('a flash that does not erase, program, set its latch, get ready, a transfer that does not end: reported: ok')

sim = Sim(silent=True)
e = fails(sim, args('info'), 'our RAM loader does not answer')
assert '--ln-loader vendor' in e and 'tlsr_c3.py log' in e and sim.log.count('BRIDGE 115200 lo ln') == 1, (e, sim.log)
print('a loader that does not start: one session, a clear message: ok')

# an image whose header the ROM does not accept is not started: the ROM model checks the header itself
good, speeds = T.LN_LOADER, T.LN_PROBE_SPEEDS
T.LN_LOADER = good[:20] + bytes([good[20] ^ 1]) + good[21:]
T.LN_PROBE_SPEEDS = ()                     # the listening at other speeds is not what this is about
try:
    sim = Sim()
    e = fails(sim, args('info'), 'our RAM loader does not answer')
    assert 'rom: header refused: header CRC' in sim.log and sim.native is None, (e, sim.log)
finally:
    T.LN_LOADER, T.LN_PROBE_SPEEDS = good, speeds
print('an image with a wrong boot header: not started by the ROM model, reported: ok')

sim = Sim(own_baud=921600)
run(sim, args('info'))
assert sim.log.count('BRIDGE 115200 lo ln') == 1 and sim.target_baud == 921600, sim.log
print('a loader whose UART comes up at 921600: found by listening there, worked with at that speed: ok')

sim = Sim(deaf=True)
e = fails(sim, args('info'), 'nothing the host sent reached it')
assert 'wait rx 0 err 0 ready' in e and sim.log.count('BRIDGE 115200 lo ln') == 1, (e, sim.log)
print('a loader that talks but hears nothing: its wait lines, no speed probing, a clear message: ok')

sim = Sim()
run(sim, args('info', run=True))
assert sim.log[-1] == 'RST' and sim.target == 'app'
print('--run: ok')


# ---- 3. frames straight to the native loader
def frame(cmd, data=b'', seq=7):
    return T.ln_frame(bytes([cmd, seq, 0]) + len(data).to_bytes(2, 'little') + data)


def ask(sim, raw):
    """Bytes to the started loader; its frames back as (type, seq, status, data)."""
    sim.out.clear()
    for b in raw:
        sim.native.feed(b)
    sim.native.poll()
    got, buf = [], bytes(sim.out)
    while T.LN_FR_END in buf:
        s, e = buf.index(T.LN_FR_START), buf.index(T.LN_FR_END)
        body = T.ln_unescape(buf[s + 1:e])
        assert zlib.crc32(body[:-4]) == int.from_bytes(body[-4:], 'little')
        got.append((body[0], body[1], body[2], body[5:-4]))
        buf = buf[e + 1:]
    return got


sim = Sim()
T.ln_connect(flasher(sim), args('info'), 115200, say=lambda *a: None)
assert sim.target == 'own'
det = lambda d: int.from_bytes(d, 'little')
bad = bytearray(frame(T.LN_INFO))
bad[3] ^= 1
assert ask(sim, bad)[0][:3] == (0xFF, 7, 1)                                         # CRC
assert ask(sim, b'\xc0\x01\x07\x00\x00\x00\xdb\x41\x00\x00\x00\xc1')[0][:3] == (0xFF, 7, 2)   # escape
assert ask(sim, b'\xc0\x01\x07\x00\r')[0][:3] == (0xFF, 7, 2)                        # raw CR: the frame ends
assert ask(sim, b'\xc0\x01\x07')[:1] == [] and ask(sim, frame(T.LN_STATUS))[0][:3] == (0x86, 7, 0)  # C0 restarts
assert ask(sim, frame(0x33))[0][:3] == (0xB3, 7, 3)
# an answer frame (bit 7 of the type) is not a request: no answer at all, so an echo of its own output ends there
status = T.ln_frame(bytes([0x86, 7, 0, 3, 0, 0, 2, 0]))
assert ask(sim, status) == [] and ask(sim, frame(0xFF)) == [] and ask(sim, frame(0x80 | T.LN_ERASE)) == []
assert ask(sim, frame(T.LN_STATUS)) and ask(sim, bytes(sim.out)) == []        # its own answer fed back
bad = bytearray(frame(T.LN_STATUS))
bad[3] ^= 1
assert ask(sim, bad)[0][:3] == (0xFF, 7, 1) and ask(sim, bytes(sim.out)) == []  # also its "CRC wrong" answer
# a request with a status is not executed
counts = dict(sim.nor.counts)
before = bytes(sim.nor.mem)
for cmd, data in [(T.LN_ERASE, (0x3000).to_bytes(4, 'little') + (0x1000).to_bytes(4, 'little')),
                  (T.LN_WRITE, (0x3000).to_bytes(4, 'little') + b'\x00' * 16), (T.LN_SRWRITE, b'\x01\x1c'),
                  (T.LN_REBOOT, b'')]:
    r = ask(sim, T.ln_frame(bytes([cmd, 7, 9]) + len(data).to_bytes(2, 'little') + data))
    assert len(r) == 1 and r[0][:3] == (cmd | 0x80, 7, 4) and det(r[0][3]) == 9, r
assert sim.nor.counts == counts and bytes(sim.nor.mem) == before and sim.target == 'own'
assert ask(sim, frame(T.LN_READ, (0x1FFFF0).to_bytes(4, 'little') + (0x20).to_bytes(4, 'little')))[0][2] == 5
assert ask(sim, frame(T.LN_READ, bytes(4) + (4097).to_bytes(4, 'little')))[0][2] == 4
assert ask(sim, frame(T.LN_ERASE, (0x1100).to_bytes(4, 'little') + (0x1000).to_bytes(4, 'little')))[0][2] == 6
sim.nor.mem[0x8000:0x8010] = b'\xff' * 8 + b'\x0f' * 8
before = bytes(sim.nor.mem)
r = ask(sim, frame(T.LN_WRITE, (0x8000).to_bytes(4, 'little') + b'\x33' * 16))[0]
assert r[2] == 7 and det(r[3]) == 0x8008 and bytes(sim.nor.mem) == before, r
w = frame(T.LN_WRITE, (0x8000).to_bytes(4, 'little') + b'\x33' * 8, seq=9)
n0 = sim.nor.counts['program']
assert ask(sim, w)[0][:3] == (0x85, 9, 0) and ask(sim, w)[0][:3] == (0x85, 9, 0)    # the repeat is not done again
assert sim.nor.counts['program'] == n0 + 1 and sim.nor.mem[0x8000:0x8008] == b'\x33' * 8
assert ask(sim, frame(T.LN_STATUS, seq=10))[0][2] == 0
assert ask(sim, w)[0][:3] == (0x85, 9, 0) and sim.nor.counts['program'] == n0 + 2   # after another request: new
c = ask(sim, frame(T.LN_CRC, (0x1234).to_bytes(4, 'little') + (0x23456).to_bytes(4, 'little')))[0]
assert det(c[3]) == zlib.crc32(bytes(sim.nor.mem[0x1234:0x1234 + 0x23456]))


def erase(addr, n, seq=7):
    return ask(sim, frame(T.LN_ERASE, addr.to_bytes(4, 'little') + n.to_bytes(4, 'little'), seq=seq))[0]


# one erase request over several units: 4 k sectors up to the 64 k boundary, a whole block, sectors after it
before = bytes(sim.nor.mem)
counts = dict(sim.nor.counts)
assert erase(0xF000, 0x12000)[:3] == (0x84, 7, 0)
assert sim.nor.counts['erase4k'] == counts['erase4k'] + 2 and sim.nor.counts['erase64k'] == counts['erase64k'] + 1
assert sim.nor.mem[0xF000:0x21000] == b'\xff' * 0x12000
assert bytes(sim.nor.mem[:0xF000]) == before[:0xF000] and bytes(sim.nor.mem[0x21000:]) == before[0x21000:]
counts = dict(sim.nor.counts)
assert erase(0x40000, 0x20000, seq=8)[:3] == (0x84, 8, 0)
assert sim.nor.counts['erase4k'] == counts['erase4k'] and sim.nor.counts['erase64k'] == counts['erase64k'] + 2
assert sim.nor.mem[0x40000:0x60000] == b'\xff' * 0x20000 and bytes(sim.nor.mem[0x60000:]) == before[0x60000:]
# a block inside a longer request that stays as it is: the first address that is not blank, the rest not touched
sim.nor.mem[0x70000:0x90000] = b'\x5a' * 0x20000
sim.nor.sr1 = 0x1C                                                    # protected: erases do nothing
r = erase(0x7F000, 0x3000, seq=9)
assert r[:3] == (0x84, 9, 9) and det(r[3]) == 0x7F000 and sim.nor.mem[0x7F000:0x82000] == b'\x5a' * 0x3000, r
sim.nor.sr1 = 0
check_violations(sim)


def flash_error(fault, raw, status, detail):
    """The request with the fault on: this error and detail; then the fault off and the same request works."""
    fault(True)
    r = ask(sim, raw(20))[0]
    assert r[2] == status and det(r[3]) == detail, (r, status, hex(detail))
    fault(False)
    sim.nor.wip = 0
    assert ask(sim, raw(21))[0][2] == 0, raw
    sim.nor.violations.clear()            # a flash left busy by its fault is the case, not a mistake of the loader


def set_fault(name):
    return lambda on: setattr(sim.nor, name, on)


sim.nor.mem[0x70000:0x72000] = b'\xff' * 0x1000 + b'\x5a' * 0x1000
erase1 = lambda seq: frame(T.LN_ERASE, (0x71000).to_bytes(4, 'little') + (0x1000).to_bytes(4, 'little'), seq=seq)
write1 = lambda seq: frame(T.LN_WRITE, (0x70123).to_bytes(4, 'little') + b'\xa5' * 0x200, seq=seq)
srw = lambda seq: frame(T.LN_SRWRITE, b'\x02\x00\x02', seq=seq)
flash_error(set_fault('no_erase'), erase1, 9, 0x71000)                         # E_ERASE: the first byte not blank
sim.nor.mem[0x71000:0x72000] = b'\x5a' * 0x1000
flash_error(set_fault('no_wel'), erase1, 10, 0x00)                             # E_WEL: status register 1
sim.nor.mem[0x71000:0x72000] = b'\x5a' * 0x1000
flash_error(set_fault('stuck_busy'), erase1, 11, 0x01)                         # E_BUSY: status register 1, WIP
flash_error(set_fault('no_program'), write1, 8, 0x70123)                       # E_VERIFY: the first byte that differs
sim.nor.mem[0x70000:0x71000] = b'\xff' * 0x1000
flash_error(set_fault('no_wel'), write1, 10, 0x00)
sim.nor.mem[0x70000:0x71000] = b'\xff' * 0x1000
flash_error(set_fault('stuck_busy'), write1, 11, 0x01)
flash_error(set_fault('no_wel'), srw, 10, 0x00)
flash_error(set_fault('stuck_busy'), srw, 11, 0x01)
sim.nor.mem[0x70000:0x72000] = b'\xff' * 0x1000 + b'\x5a' * 0x1000
for op, raw, detail in [(0x20, erase1, 0x71000), (0x02, write1, 0x70123), (0x03, write1, 0x70123),
                        (0x05, erase1, 0x71000)]:
    def spi_fault(on, op=op):
        sim.spi_fail = op if on else None
    flash_error(spi_fault, raw, 12, detail)                                    # E_QSPI: where it was
    sim.nor.mem[0x70000:0x72000] = b'\xff' * 0x1000 + b'\x5a' * 0x1000
    sim.nor.wel = False
check_violations(sim)
print('an erase over several units; every flash error with its detail, the next request works: ok')
sim.out.clear()
for b in b'version\r\n':
    sim.native.feed(b)
sim.native.poll()
assert bytes(sim.out) == b'C3LN 2 ready\r\n', bytes(sim.out)
check_violations(sim)
print('frames straight to the loader (errors, resync, repeat, CRC, version): ok')

# the start lines and the wait line: until a valid line or frame came, every 200 ms (154 polls of the fake's clock)
sim = Sim()
sim.native = T_native = NativeLoader(sim, sim.nor)
T_native.lib.sim_cycles_step(208333)
sim.mode, sim.target = 'bridge', 'own'
T_native.start()
assert bytes(sim.out).startswith(b'\r\nC3LN 2 rom clock\r\n\r\nC3LN 2 init 1 2 3 4 5 ready\r\n'), bytes(sim.out)
sim.out.clear()
for _ in range(160):
    T_native.lib.loader_poll()
assert bytes(sim.out) == b'\r\nC3LN 2 wait rx 0 err 0 ready\r\n', bytes(sim.out)
sim.out.clear()
for b in b'hello\r':                                  # not a valid line: still waiting, the bytes counted
    T_native.feed(b)
for _ in range(160):
    T_native.lib.loader_poll()
assert bytes(sim.out) == b'\r\nC3LN 2 wait rx 6 err 0 ready\r\n', bytes(sim.out)
sim.out.clear()
for b in b'version\r':
    T_native.feed(b)
for _ in range(400):
    T_native.lib.loader_poll()
assert bytes(sim.out) == b'C3LN 2 ready\r\n', bytes(sim.out)
print('start lines, the wait line every 200 ms until "version" came: ok')


def fresh():
    """A loader just started, nothing heard yet."""
    s = Sim()
    s.native = NativeLoader(s, s.nor)
    s.native.lib.sim_cycles_step(208333)
    s.mode, s.target = 'bridge', 'own'
    s.native.start()
    s.out.clear()
    return s


def polls(s, n=160):
    for _ in range(n):
        s.native.lib.loader_poll()
    return bytes(s.out)


# its own output coming back (an answer frame) is not the host: the wait line goes on
sim = fresh()
for b in status:
    sim.native.feed(b)
assert polls(sim) == b'\r\nC3LN 2 wait rx %d err 0 ready\r\n' % len(status), bytes(sim.out)
# a "baudrate" line with a speed that is not taken changes nothing and is not the host either: below the range the
# bridge follows, above it, and one inside it that UART0's divider cannot make (a slower APB0 clock in the fake)
for line, apb in [(b'baudrate 1200\r', 0), (b'baudrate 2399\r', 0), (b'baudrate 5000001\r', 0),
                  (b'baudrate 4000000\r', 2000000)]:
    sim = fresh()
    sim.native.lib.sim_baud_apb_hz(apb or 40000000)
    events = list(sim.native.events)
    for b in line:
        sim.native.feed(b)
    out = polls(sim)
    sim.native.lib.sim_baud_apb_hz(40000000)
    assert not any(x.startswith('own: baud') for x in sim.log) and sim.target_baud == 115200, (line, sim.log)
    assert sim.native.events == events, (line, sim.native.events)              # no drain
    assert out == b'\r\nC3LN 2 wait rx %d err 0 ready\r\n' % len(line), (line, out)
sim = fresh()
for b in b'baudrate 2400\r':
    sim.native.feed(b)
assert polls(sim, 400) == b'' and sim.target_baud == 2400 and sim.native.events[-1] == 1, (sim.log, sim.native.events)
# the bridge follows exactly the range the loader takes: the bounds are written down in the loader, in the bridge's
# scanner and in its Python twin, and the bridge builds its LN882H scanner with the loader's lower bound


def source(*path):
    with open(os.path.join(ROOT, *path)) as f:
        return f.read()


def number(pattern, text, what):
    m = re.search(pattern, text)
    assert m, what + ': not found'
    return int(m.group(1))


loader_h, lnscan_h = source('loaders', 'ln882h', 'loader.h'), source('src', 'lnscan.h')
model_py = source('tests', 'lnscan_model.py')
lows = [number(r'#define LN_BAUD_MIN (\d+)', loader_h, 'loader.h LN_BAUD_MIN'),
        number(r'#define LN_BAUD_MIN (\d+)', lnscan_h, 'lnscan.h LN_BAUD_MIN'), lnscan_model.LN_BAUD_MIN]
highs = [number(r'#define LN_BAUD_MAX (\d+)', loader_h, 'loader.h LN_BAUD_MAX'),
         number(r'baud <= (\d+) \? baud : 0', lnscan_h, 'lnscan.h upper bound'),
         number(r'<= baud <= (\d+) else 0', model_py, 'lnscan_model.py upper bound')]
assert len(set(lows)) == 1 and len(set(highs)) == 1, (lows, highs)
for baud, taken in [(lows[0] - 1, 0), (lows[0], lows[0]), (highs[0], highs[0]), (highs[0] + 1, 0)]:
    scan = lnscan_model.LnScan(lowest=lnscan_model.LN_BAUD_MIN)
    assert [scan.feed(b) for b in b'baudrate %d\r' % baud][-1] == taken, baud
assert re.search(r'LineBaudScan\(\s*"baudrate "\s*,\s*false\s*,\s*LN_BAUD_MIN\s*\)', source('src', 'main.cpp')), \
    'src/main.cpp: the LN882H scanner of the bridge is not built with LN_BAUD_MIN'
print('an echoed answer and a "baudrate" line with a speed that is not taken: ignored, still waiting; '
      'one speed range in loader and bridge: ok')


class Canned:
    """A port that answers anything with the given bytes."""
    def __init__(self, data):
        self.data = bytearray(data)
        self.in_waiting = 0

    def write(self, d):
        self.in_waiting = len(self.data)

    def read(self, n=1):
        d = bytes(self.data[:n])
        del self.data[:n]
        self.in_waiting = len(self.data)
        return d


for text, want in [(b'\r\nC3LN fault 03 pc 20000abc lr 20000def\r\n', 'C3LN fault 03 pc 20000abc'),
                   (b'\r\nC3LN 2 init 1 2 3 4 5 ready\r\n', 'started again')]:
    try:
        T.LnLink(Canned(text)).call(T.LN_STATUS, timeout=0.2, tries=1)
        raise AssertionError('no error')
    except T.FlasherError as e:
        assert want in str(e), e
print('a fault line or a new start banner during a command: reported: ok')
for seen, want in [(b'\r\nC3LN 2 init 1 2 3', 'stopped in init stage 3 (QSPI set-up)'),
                   (b'\r\nC3LN 2 init 1 2 3 4 5 ready\r\n', 'then fell silent'),
                   (b'\r\nC3LN 2 init 1\r\nC3LN fault 03 pc 20000123 lr 20000456\r\n', 'exception'),
                   (b'\r\nC3LN 2 rom clock\r\n\xff\x13', 'stopped there, or UART0 now runs at another speed'),
                   (b'\r\nC3LN 2 init 1 2 3 4 5 ready\r\n\r\nC3LN 2 wait rx 0 err 0 ready\r\n',
                    'nothing the host sent reached it'),
                   (b'\r\nC3LN 2 wait rx 27 err 9 ready\r\n', '27 bytes with 9 receive errors'),
                   (b'\r\nC3LN 2 wait rx 9 err 0 error 13 at 4\r\n', 'no valid "version" line'),
                   (b'\xff\x00\xff', 'nothing came'), (b'garbage', "came only 7 bytes of something else")]:
    e = T.ln_own_silent(types.SimpleNamespace(seen=seen))
    assert want in e and 'tlsr_c3.py log' in e and '--ln-loader vendor' in e, e
print('the messages for a loader that does not answer: ok')
print('all LN882H loader tests passed')
