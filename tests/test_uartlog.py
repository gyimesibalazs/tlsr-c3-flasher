"""UART log (firmware 0.25): src/uartlog.cpp built natively (tests/uartlog_sim) on a made-up session, its export
decoded by tlsr_c3.py. A short session must come back record for record; a long one (a catch and 2 MB read) must
keep its start for good, its end in the ring, and say where blocks were dropped. Needs g++."""
import os, sys, subprocess, tempfile
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..'))
import tlsr_c3 as T

d = tempfile.mkdtemp()
exe = os.path.join(d, 'uartlog_sim')
subprocess.check_call(['g++', '-std=c++17', '-O2', '-o', exe, os.path.join(HERE, 'uartlog_sim', 'uartlog_sim.cpp'),
                       os.path.join(HERE, '..', 'src', 'uartlog.cpp')])


def sim(scenario):
    bin_, rec = os.path.join(d, scenario + '.bin'), os.path.join(d, scenario + '.txt')
    stats = subprocess.check_output([exe, scenario, bin_, rec]).decode()
    st = dict(kv.split('=') for kv in stats.split())
    recs = []
    t_first = None
    for line in open(rec):
        t, tag, hx = (line.split() + [''])[:3]
        t = int(t)
        t_first = t if t_first is None else t_first
        recs.append(((t - t_first) & 0xFFFFFFFF, int(tag), bytes.fromhex(hx)))
    return open(bin_, 'rb').read(), recs, st


def records(entries):
    return [e for e in entries if e[0] != 'gap']


# short: everything fits; a record that crosses a block end comes back in pieces with the same time, so the bytes
# are compared per direction, the events with their times
data, recs, st = sim('small')
entries = T.ulog_parse(data)
assert not any(e[0] == 'gap' for e in entries)
for tag in (1, 2):
    assert b''.join(p for t, g, p in entries if g == tag) == b''.join(p for t, g, p in recs if g == tag), tag
assert [(t, p) for t, g, p in entries if g == 3] == [(t, p) for t, g, p in recs if g == 3]
assert int(st['dropped']) == 0 and int(st['raw']) > 0
text = T.ulog_text(entries)
assert 'this 5-byte pattern 30 times in a row' in text and '# baud 921600' in text, text[:2000]
assert 'this 1-byte pattern' in text             # the erased flash

# long: 2 MB read; the start (catch, link, speed change) is kept, the end is in the ring, a gap between
data, recs, st = sim('long')
entries = T.ulog_parse(data)
gaps = [e for e in entries if e[0] == 'gap']
assert len(gaps) == 1 and gaps[0][1] == int(st['dropped']) > 0, (gaps, st)
events = [p for t, g, p in records(entries) if g == 3]
assert events[:2] == [b'Beken download, 115200 baud', b'target reset (catch)'] and events[-1] == b'end', events
assert b'baud 921600' in events
assert len(data) <= 112 * 1024 and int(st['stored']) == len(data)
# the end of the session is complete: what came from the target after the gap is the end of all it sent, with the
# same times
tail = records(entries[entries.index(gaps[0]) + 1:])
rx_tail = b''.join(p for t, g, p in tail if g == 2)
rx_all = b''.join(p for t, g, p in recs if g == 2)
assert len(rx_tail) > 50000 and rx_all.endswith(rx_tail[-50000:])
assert tail[-1][0] == recs[-1][0] and tail[-1][2] == b'end'
# Wi-Fi on: a store of 26 k; its first part shrinks so that the ring holds a block of the worst case. The start and
# the end of the session are still there.
long_st, long_data = st, data
data, recs, st = sim('long-wifi')
entries = T.ulog_parse(data)
assert int(st['cap']) == 26 * 1024 and len(data) <= 26 * 1024 and int(st['stored']) == len(data), st
assert records(entries)[0][2] == b'Beken download, 115200 baud' and records(entries)[-1][2] == b'end'
gaps = [e for e in entries if e[0] == 'gap']
assert len(gaps) == 1 and gaps[0][1] == int(st['dropped']) > 0, (gaps, st)
tail = records(entries[entries.index(gaps[0]) + 1:])
rx_tail = b''.join(p for t, g, p in tail if g == 2)
assert len(rx_tail) > 4000 and rx_all.endswith(rx_tail), len(rx_tail)
# less heap than the smallest store: no log, every block counted as dropped
data, recs, st = sim('long-nomem')
assert data == b'' and int(st['cap']) == 0 and int(st['dropped']) == int(st['blocks']) > 0, st
# one direction without a pause over several blocks: a record is as long as its 2-byte length allows and the next
# one takes over, so the export decodes and holds every byte
data, recs, st = sim('stream')
entries = T.ulog_parse(data)
assert not any(e[0] == 'gap' for e in entries) and int(st['dropped']) == 0, st
rx_all = b''.join(p for t, g, p in recs if g == 2)
assert len(rx_all) == 60000 and b''.join(p for t, g, p in entries if g == 2) == rx_all
assert max(len(p) for t, g, p in entries if g == 2) == 16383
assert [p for t, g, p in entries if g == 3] == [b'download', b'end']
# BLE on, then Wi-Fi switched on and off: the store is still sized with the reserve of the BLE stack
data, recs, st = sim('ble-wifi')
assert int(st['cap']) == 26 * 1024, st
entries = T.ulog_parse(data)
assert records(entries)[0][2] == b'session' and records(entries)[-1][2] == b'end'
st, data = long_st, long_data

# src/tuart.cpp on a model of the UART driver's pins (tests/uartlog_sim/tuart_sim.cpp): the TX pin handed to
# another owner in a running session. What that owner drives on the pin must stay when the session ends, the
# session and its log go on, and bytes received before the hand-over are still read.
exe = os.path.join(d, 'tuart_sim')
subprocess.check_call(['g++', '-std=c++17', '-O2', '-Wall', '-Wextra', '-I', os.path.join(HERE, 'bk_sim', 'stub'),
                       '-o', exe, os.path.join(HERE, 'uartlog_sim', 'tuart_sim.cpp'),
                       os.path.join(HERE, '..', 'src', 'tuart.cpp'), os.path.join(HERE, '..', 'src', 'uartlog.cpp')])
bin_ = os.path.join(d, 'tuart.bin')
out = subprocess.check_output([exe, bin_]).decode()
res = dict(kv.split('=', 1) for line in out.splitlines() for kv in line.split(' ') if '=' in kv)
assert res['began'] == '1' and res['tx_attached'] == '1' and res['on_after'] == '1', out
assert res['kept_running'] == '1' and res['kept_end'] == '1', out   # the new owner's output is not switched off
assert res['avail'] == '12' and out.count('read=before after ') == 1, out
assert res['tx_again'] == '1' and res['released'] == '1', out
entries = records(T.ulog_parse(open(bin_, 'rb').read()))
events = [p for t, g, p in entries if g == 3]
assert events[0] == b'target log, 115200 baud' and events[-1] == b'end' and len(events) == 3, events
assert b''.join(p for t, g, p in entries if g == 2) == b'before after'

print('uartlog: all checks passed (long session: %s blocks, %s dropped, %s bytes of records, %d bytes stored)'
      % (st['blocks'], st['dropped'], st['raw'], len(data)))
