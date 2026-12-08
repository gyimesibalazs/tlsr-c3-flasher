"""The LN882H loader as built (a fresh build of loaders/ln882h when the Arm compiler is at hand, so that the sources are
what is tested; else the image embedded in tlsr_c3.py, which test_ln_loader.py compares with a fresh build) run in the
unicorn CPU emulator (Cortex-M4), against register-level models of what it touches: the clock tree (crystal, PLL, AHB
and APB0 dividers with their update bits), UART0 with its clock gate, reset and the pin functions of A2 / A3, the QSPI
controller (DesignWare SSI) with the SPI NOR flash of ln_nor_model.py behind it, the flash cache, the chip reset,
SysTick, the NVIC and VTOR. This checks what the native test cannot: the boot header and vector table, the start-up
code, the linker script and the register-level driver. tlsr_c3.py's own frame code talks to it (LnLink over a port
that runs the emulator).

The register models follow the SDK's register descriptions. UART0's bit rate is computed from the modelled APB0 clock
and its divider (BRR = 16 * APB0 / baud at 8x oversampling, 8 * APB0 / baud at 16x, the SDK's formula); a byte sent at
a rate more than 3 % off the host's arrives as 0xFF, a byte received at a wrong rate is lost with a framing error. Bytes
only pass when UART0's clock is on, it is out of reset and enabled, and A2 / A3 are given to it. The ROM's hand-over
state is not known; the main run starts from one where the ROM's UART divider does not fit the clock it hands over
with (what the first real run looked like), others from a ROM that leaves everything fitting and from a PLL that is
off. The QSPI model counts as violations what a DesignWare SSI would not do as intended (configuration written while
enabled, data while disabled, a transfer without the slave selected, a frame size or mode other than 8-bit standard
SPI, receive data not read, an SPI clock above 25 MHz).

Time. The core's clock is counted from the instructions executed, two core cycles each: a little less than what the
loader's polled loops (loads, stores, branches) cost on the chip, so the loader looks slightly faster here than it is.
Against that clock:
- the QSPI controller shifts a byte in 8 * BAUDR AHB cycles. Its transmit and receive FIFOs hold 16 entries. A
  transmit-only transfer ends, with CS released, when the shifter finds the transmit FIFO empty: bytes written after
  that reach the flash as a new command, as on the chip. In an EEPROM read the bytes come in one per byte time and
  one that finds the receive FIFO full is lost. The status register (busy, FIFO levels) follows.
- UART0 sends from a 16-entry FIFO, a byte in ten bit times of its divider and clock; the FIFO level, "FIFO full"
  and "transmission complete" follow. A change of the divider, of UART0's set-up or of a clock, a UART reset or the
  chip reset while bytes are still on their way is a violation (the bytes come out as 0xFF): a missing wait for the
  end of the transmission shows. A busy wait on a full or draining FIFO is not run turn by turn: the clock jumps to
  the end of the byte being sent.
Not tied to that clock: SysTick (it advances as it is read), the host's bytes (there as soon as they are sent) and
the flash (busy for a number of status polls). Not modelled: the controller's start latency and bus wait states.

Needs the unicorn package (pip install unicorn). Without it nothing is tested: the script says SKIPPED and exits with
77 (0 only when the test ran and passed)."""
import importlib.util, os, re, struct, sys, zlib
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import tlsr_c3 as T
from ln_nor_model import Nor, SEED, rand_bytes
from ln_sim import rom_accepts

try:
    import unicorn as U
    from unicorn import arm_const as A
except ImportError:
    print('LN882H loader emulation: SKIPPED, the unicorn package is not installed (pip install unicorn)')
    sys.exit(77)

ROM_SP, ROM_VTOR = 0x20047F00, 0x00010000
XTAL = 40e6
BRR_115200 = 5555                         # what the SDK's formula gives for 115200 at a 40 MHz APB, 8x oversampling
CYCLES_PER_INSN = 2                       # the time base: core cycles counted per executed instruction
FIFO = 16                                 # entries of the QSPI controller's and UART0's FIFOs
# hand-over states of the ROM: clock source, PLL control, AHB divider - 1, APB0 divider - 1, UART divider
ROM_STATES = {
    # on the PLL at 160 MHz with APB0 undivided, but the divider of a 40 MHz APB0: the UART runs 4x too fast
    'misfit': dict(clk_sel=1, pll_ctrl=0x8008, awo_div=0, cmp_div=0, brr=BRR_115200),
    # the crystal, APB0 40 MHz, the divider for it: the ROM's UART still fits
    'fits': dict(clk_sel=0, pll_ctrl=0x8008, awo_div=0, cmp_div=0, brr=BRR_115200),
    # the PLL off: the loader has to stay on the crystal
    'pll_off': dict(clk_sel=0, pll_ctrl=0x0008, awo_div=0, cmp_div=0, brr=BRR_115200),
}


class Chip:
    def __init__(self, image, nor, rom='misfit'):
        self.nor = nor
        self.uc = uc = U.Uc(U.UC_ARCH_ARM, U.UC_MODE_THUMB | U.UC_MODE_MCLASS)
        try:
            uc.ctl_set_cpu_model(A.UC_CPU_ARM_CORTEX_M4)
        except (AttributeError, U.UcError):
            pass
        uc.mem_map(0x20000000, 0x60000)                       # SRAM0..SRAM3
        uc.mem_write(0x20000000, image)
        st = ROM_STATES[rom]
        self.rx, self.tx = bytearray(), bytearray()
        self.host_baud = 115200
        self.send_baud = 0                                     # the host sends at another rate than it receives
        self.garbled_out = self.lost_in = 0
        self.violations, self.events = [], []
        # SYSC_CMP: UART0 and GPIOA clocks on (the ROM uses them), QSPI, cache clocks and flash pads off, nothing in
        # reset, A2 / A3 given to UART0
        self.cmp = {0x00: 0, 0x04: st['cmp_div'], 0x10: 0x410, 0x14: 0xFFFFFFFF, 0x18: 0, 0x1C: 0x0C,
                    0x20: 0x03020000}
        self.awo = {0x00: 0, 0x04: st['awo_div'], 0x0C: 0x1F, 0x10: st['clk_sel'], 0x14: 0, 0x70: st['pll_ctrl'],
                    0x74: 0x200, 0x9C: 0}
        self.ahb_div, self.apb_div = st['awo_div'] + 1, st['cmp_div'] + 1     # the dividers in effect
        self.gpioa_ddr = 0
        self.uart = dict(cr1=0x802D, cr2=0, cr3=0, brr=st['brr'], fe=0)
        self.now = 0                                           # core cycles since the start
        self.blocks = {}                                       # instructions per translated block
        # UART0's transmitter: the bytes waiting in the FIFO, the byte in the shifter and when its stop bit ends
        self.u_fifo, self.u_shift, self.u_t, self.u_tc = [], None, 0, True
        self.cache = 1                                         # the cache on, as after a boot from flash
        self.q = dict(ctrlr0=0x70000, ctrlr1=0, ssienr=0, ser=0, baudr=2, imr=0x3F, rsd=0)
        # the QSPI controller: transmit FIFO, the bytes sent since CS went low, the phase (idle | tx | rx) and when
        # its current byte ends, the flash's answer still to come, the receive FIFO
        self.q_fifo, self.q_sent, self.q_phase, self.q_t = bytearray(), bytearray(), 'idle', 0
        self.q_in, self.q_rx, self.q_done, self.q_lost = bytearray(), bytearray(), False, 0
        self.cvr = 0
        self.vtor = ROM_VTOR
        self.rebooted = False
        uc.mmio_map(0x40000000, 0x10000, self.rd_apb, None, self.wr_apb, None)
        uc.mmio_map(0x40100000, 0x1000, self.rd_awo, None, self.wr_awo, None)
        uc.mmio_map(0x40200000, 0x1000, self.rd_qspi, None, self.wr_qspi, None)
        uc.mmio_map(0x20200000, 0x1000, self.rd_cache, None, self.wr_cache, None)
        uc.mmio_map(0xE000E000, 0x1000, self.rd_scs, None, self.wr_scs, None)
        uc.hook_add(U.UC_HOOK_MEM_INVALID, self.bad_access)
        uc.hook_add(U.UC_HOOK_BLOCK, self.block)
        # the ROM's hand-over as far as it is known: it checks the boot header, then, on its own stack and with
        # interrupts on, jumps to the reset vector of the vector table the header names
        refused = rom_accepts(image)
        assert refused is None, 'the ROM would not start this image: %s' % refused
        load, vectors = struct.unpack_from('<I', image, 0)[0], struct.unpack_from('<I', image, 12)[0]
        reset = struct.unpack_from('<I', image, vectors - load + 4)[0]
        uc.reg_write(A.UC_ARM_REG_SP, ROM_SP)
        self.pc = reset

    def bad_access(self, uc, access, addr, size, value, _):
        self.violations.append('access to unmapped 0x%08x at pc 0x%08x' % (addr, uc.reg_read(A.UC_ARM_REG_PC)))
        return False

    # ---- the time base
    def block(self, uc, addr, size, _):
        """A block of code begins: its instructions are counted (a Thumb instruction is two half-words when the
        first one's top five bits are 11101, 11110 or 11111)."""
        n = self.blocks.get((addr, size))
        if n is None:
            code = uc.mem_read(addr, size)
            n = i = 0
            while i < size:
                i += 4 if code[i + 1] >> 3 >= 0x1D else 2
                n += 1
            self.blocks[(addr, size)] = n
        self.now += n * CYCLES_PER_INSN

    # ---- the clock tree: core = crystal, or the PLL at crystal * multiplier / 2; AHB = core / div; APB0 = AHB / div
    def core_hz(self):
        if self.awo[0x10] & 1:
            if not self.awo[0x70] & 0x8000:
                if 'the core switched to the PLL while it is off' not in self.violations:
                    self.violations.append('the core switched to the PLL while it is off')
                self.uc.emu_stop()
            return XTAL * (self.awo[0x70] & 0x1F) / 2
        return XTAL

    def ahb_hz(self):
        return self.core_hz() / self.ahb_div

    def apb_hz(self):
        return self.ahb_hz() / self.apb_div

    # ---- UART0 0x40002000: the bit rate from APB0 and the divider; the pins A2 (TX) and A3 (RX)
    def uart_baud(self):
        brr = self.uart['brr'] & 0x7FFFF
        return (16 if self.uart['cr1'] & 0x8000 else 8) * self.apb_hz() / brr if brr else 0

    def uart_fits(self, baud=0):
        return abs(self.uart_baud() / (baud or self.host_baud) - 1) < 0.03

    def uart_live(self, dir_bit, pin, func):
        return (self.cmp[0x10] & 0x400 and self.cmp[0x14] & 0x400 and self.uart['cr1'] & 1 and
                self.uart['cr1'] & dir_bit and self.cmp[0x1C] & (1 << pin) and not self.gpioa_ddr & (1 << pin) and
                (self.cmp[0x20] >> (8 * pin)) & 0x3F == func)

    # UART0's transmitter in time
    def u_byte(self):
        """Core cycles a byte takes on the wire: start bit, 8 data bits, stop bit."""
        baud = self.uart_baud()
        return 10 * self.core_hz() / baud if baud else 1e12

    def u_step(self):
        """The transmitter up to now: the bytes whose stop bit has ended are with the host."""
        while self.u_shift is not None and self.u_t <= self.now:
            self.tx.append(self.u_shift)
            if self.u_fifo:
                self.u_shift = self.u_fifo.pop(0)
                self.u_t += self.u_byte()
            else:
                self.u_shift = None
                self.u_tc = True

    def u_send(self, value):
        if len(self.u_fifo) >= FIFO:
            self.violations.append('UART0: a byte written to a full transmit FIFO')
            return
        self.u_tc = False
        if self.u_shift is None:
            self.u_shift, self.u_t = value, self.now + self.u_byte()
        else:
            self.u_fifo.append(value)

    def u_state(self):
        """What a byte on its way depends on."""
        return self.uart_baud(), self.core_hz(), bool(self.uart_live(8, 2, 2))

    def u_changed(self, before, what):
        """After a register write: bytes still on their way when their speed or set-up changed do not arrive."""
        pending = len(self.u_fifo) + (self.u_shift is not None)
        if pending and (before is None or self.u_state() != before):
            self.violations.append('UART0: %d bytes not sent yet when %s' % (pending, what))
            self.tx += b'\xff' * pending
            self.garbled_out += pending
            self.u_fifo, self.u_shift, self.u_tc = [], None, True

    def rx_ready(self):
        """The next byte from the host as UART0 receives it; a byte at a wrong rate is lost with a framing error."""
        while self.rx:
            if not self.uart_live(4, 3, 3):
                self.rx.pop(0)
                self.lost_in += 1
            elif not self.uart_fits(self.send_baud):
                self.rx.pop(0)
                self.lost_in += 1
                self.uart['fe'] = 1
            else:
                return True
        return False

    def rd_apb(self, uc, off, size, _):
        if 0x2000 <= off < 0x3000:
            if not self.cmp[0x10] & 0x400:
                self.violations.append('UART0 read with its clock off')
            r = off - 0x2000
            if r in (0x00, 0x04, 0x08, 0x0C):
                return self.uart[{0: 'cr1', 4: 'cr2', 8: 'cr3', 12: 'brr'}[r]]
            self.u_step()
            if r == 0x1C:
                if len(self.u_fifo) >= FIFO:                       # a wait for room: on to the end of this byte
                    self.now = max(self.now, self.u_t)
                    self.u_step()
                full = len(self.u_fifo) >= FIFO
                return ((0x40 if self.u_tc else 0) | (0 if full else 0x80) | (0x1000000 if full else 0) |
                        (0x20 if self.rx_ready() else 0) | (2 if self.uart['fe'] else 0))  # TC TXE TXFULL RXNE FE
            if r == 0x24:
                return self.rx.pop(0) if self.rx_ready() else 0
            if r == 0x2C:
                if self.u_fifo:                                    # a wait for the FIFO to empty: the same
                    self.now = max(self.now, self.u_t)
                    self.u_step()
                return len(self.u_fifo) << 16                      # transmit FIFO level
            return 0
        if off == 0xC018:
            return self.gpioa_ddr
        return self.cmp.get(off, 0)

    def wr_apb(self, uc, off, size, value, _):
        self.u_step()
        before = self.u_state()
        self.wr_apb_reg(off, value)
        self.u_changed(before, 'a register changed its speed or set-up (0x%05x = 0x%x)' % (off, value))

    def wr_apb_reg(self, off, value):
        if 0x2000 <= off < 0x3000:
            if not self.cmp[0x10] & 0x400:
                self.violations.append('UART0 written with its clock off')
            r = off - 0x2000
            if r in (0x00, 0x04, 0x08, 0x0C):
                self.uart[{0: 'cr1', 4: 'cr2', 8: 'cr3', 12: 'brr'}[r]] = value
                if r == 0x0C:
                    self.events.append(('brr', value))
            elif r == 0x20:
                if value & 2:
                    self.uart['fe'] = 0
                if value & 0x40:
                    self.u_tc = False                              # until the next byte has left
            elif r == 0x28:
                if not self.uart_live(8, 2, 2):
                    self.violations.append('UART0: a byte sent while it or A2 is not set up')
                elif self.uart_fits():
                    self.u_send(value & 0xFF)
                else:
                    self.u_send(0xFF)
                    self.garbled_out += 1
            return
        if off == 0xC018:
            self.gpioa_ddr = value & 0xFFFF
            return
        if off == 0x14 and not value & 0x400:
            self.u_changed(None, 'UART0 was reset')
            self.uart = dict(cr1=0, cr2=0, cr3=0, brr=0, fe=0)       # UART0 held in reset: its reset values
            self.events.append('uart0 reset')
        if off == 0x00:
            if value & 1:
                self.apb_div = (self.cmp[0x04] & 0xF) + 1
            value = 0                                              # the update bits read back as 0
        self.cmp[off] = value

    # ---- SYSC_AWO: the clock source, the PLL, the AHB divider, the chip reset
    def rd_awo(self, uc, off, size, _):
        return self.awo.get(off, 0)

    def wr_awo(self, uc, off, size, value, _):
        self.u_step()
        if off == 0x0C and not value & 0x10:
            self.u_changed(None, 'the chip was reset')
            self.rebooted = True
            uc.emu_stop()
            return
        before = self.u_state()
        if off == 0x00:
            if value & 1:
                self.ahb_div = (self.awo[0x04] & 0xF) + 1
            value = 0
        self.awo[off] = value
        if off == 0x10:
            self.core_hz()                                         # a switch to a PLL that is off stops the core
        self.u_changed(before, 'a clock changed (0x%03x = 0x%x)' % (off, value))

    # ---- the flash cache
    def rd_cache(self, uc, off, size, _):
        return self.cache if off == 0 else 0

    def wr_cache(self, uc, off, size, value, _):
        if off == 0:
            self.cache = value & 1

    # ---- SysTick and the SCB
    def rd_scs(self, uc, off, size, _):
        if off == 0x18:
            self.cvr = (self.cvr - 50000) & 0xFFFFFF                # time passes as it is read
            return self.cvr
        if off == 0xD08:
            return self.vtor
        return 0

    def wr_scs(self, uc, off, size, value, _):
        if off == 0x18:
            self.cvr = 0
        elif off == 0xD08:
            self.vtor = value
        elif off == 0xD0C:
            self.violations.append('core reset (AIRCR) instead of the chip reset')
            uc.emu_stop()

    # ---- QSPI: DesignWare SSI, in time
    def q_byte(self):
        """Core cycles a byte takes on the wire: 8 clocks of AHB / BAUDR."""
        return 8 * self.q['baudr'] * self.ahb_div

    def q_step(self):
        """The controller up to now. A transfer starts with the first byte in the transmit FIFO once the controller
        is enabled and the slave selected, and goes on while the shifter finds a byte in the FIFO at the end of the
        one before; then CS goes high (transmit only), or the bytes of the flash's answer come in (EEPROM read)."""
        q = self.q
        tmod = (q['ctrlr0'] >> 8) & 3
        while True:
            if self.q_phase == 'idle':
                if not (q['ssienr'] and q['ser'] and self.q_fifo):
                    return
                if q['ser'] != 1:
                    self.violations.append('QSPI: slave select 0x%x' % q['ser'])
                if tmod not in (1, 3):
                    self.violations.append('QSPI: a transfer in mode %d' % tmod)
                self.q_phase, self.q_t = 'tx', self.now + self.q_byte()
                self.q_sent = bytearray([self.q_fifo.pop(0)])
            elif self.q_t > self.now:
                return
            elif self.q_phase == 'tx':
                if self.q_fifo:
                    self.q_sent.append(self.q_fifo.pop(0))
                    self.q_t += self.q_byte()
                elif tmod == 3:
                    self.q_in = bytearray(self.nor.transfer(bytes(self.q_sent), q['ctrlr1'] + 1))
                    self.q_phase = 'rx'
                    self.q_t += self.q_byte()
                else:
                    self.nor.transfer(bytes(self.q_sent), 0)       # CS high: what the flash got as one command
                    self.q_phase = 'idle'
            else:
                byte = self.q_in.pop(0)
                if len(self.q_rx) < FIFO:
                    self.q_rx.append(byte)
                else:
                    self.q_lost += 1                               # receive FIFO overflow
                if self.q_in:
                    self.q_t += self.q_byte()
                else:
                    self.q_phase, self.q_done = 'idle', True

    def q_end(self):
        """SSIENR 1 -> 0: the controller stops and its FIFOs are emptied."""
        if self.q_phase != 'idle' or self.q_fifo:
            self.violations.append('QSPI: disabled in the middle of a transfer (%s, %d bytes waiting)' % (
                self.q_phase, len(self.q_fifo)))
        if self.q_lost:
            self.violations.append('QSPI: %d received bytes lost, the receive FIFO was full' % self.q_lost)
        if self.q_rx:
            self.violations.append('QSPI: %d received bytes not read' % len(self.q_rx))
        self.q_fifo, self.q_sent, self.q_phase = bytearray(), bytearray(), 'idle'
        self.q_in, self.q_rx, self.q_done, self.q_lost = bytearray(), bytearray(), False, 0

    def rd_qspi(self, uc, off, size, _):
        self.q_step()
        if off == 0x28:                                            # BUSY, TFNF, TFE, RFNE
            return ((0x01 if self.q_phase != 'idle' else 0) | (0x02 if len(self.q_fifo) < FIFO else 0) |
                    (0x04 if not self.q_fifo else 0) | (0x08 if self.q_rx else 0))
        if off == 0x60:
            if not self.q_rx:
                self.violations.append('QSPI: DR read with nothing received')
                return 0
            return self.q_rx.pop(0)
        return {0x00: self.q['ctrlr0'], 0x04: self.q['ctrlr1'], 0x08: self.q['ssienr'], 0x10: self.q['ser'],
                0x14: self.q['baudr'], 0x2C: self.q['imr'], 0xF0: self.q['rsd']}.get(off, 0)

    def wr_qspi(self, uc, off, size, value, _):
        self.q_step()
        names = {0x00: 'ctrlr0', 0x04: 'ctrlr1', 0x14: 'baudr', 0xF0: 'rsd'}
        if off in names:
            if self.q['ssienr']:
                self.violations.append('QSPI: %s written while enabled' % names[off])
            self.q[names[off]] = value
            if off == 0x00 and value & ~0x300 != 0x70000:
                self.violations.append('QSPI: CTRLR0 0x%x is not 8-bit standard SPI mode 0' % value)
            if off == 0x14 and (value < 2 or value & 1 or self.ahb_hz() / value > 25e6):
                self.violations.append('QSPI: clock divider %d at a %.0f MHz AHB' % (value, self.ahb_hz() / 1e6))
        elif off == 0x08:
            if self.q['ssienr'] and not value & 1:
                self.q_end()
            self.q['ssienr'] = value & 1
        elif off == 0x10:
            if self.q_phase != 'idle':
                self.violations.append('QSPI: slave select written during a transfer')
            self.q['ser'] = value
        elif off == 0x2C:
            self.q['imr'] = value
        elif off == 0x60:
            if not self.q['ssienr']:
                self.violations.append('QSPI: DR written while disabled')
            elif self.q_phase == 'rx' or self.q_done:
                self.violations.append('QSPI: DR written after the command of an EEPROM read had gone out')
            elif len(self.q_fifo) >= FIFO:
                self.violations.append('QSPI: DR written with the transmit FIFO full')
            else:
                self.q_fifo.append(value & 0xFF)
        else:
            self.violations.append('QSPI: write to 0x%x' % off)
        self.q_step()

    # ---- running
    def run(self, count=200000):
        if self.rebooted:
            return
        try:
            self.uc.emu_start(self.pc | 1, 0xFFFFFFFF, count=count)
        except U.UcError as e:
            self.violations.append('emulation stopped at 0x%08x: %s' % (self.uc.reg_read(A.UC_ARM_REG_PC), e))
            raise AssertionError(self.violations)
        self.pc = self.uc.reg_read(A.UC_ARM_REG_PC)
        m = re.search(rb'C3LN fault[ -~]*', self.tx)
        assert not m, m.group(0)

    def until(self, pattern, budget=200):
        for _ in range(budget):
            m = re.search(pattern, self.tx)
            if m:
                return m
            self.run()
        raise AssertionError('not seen: %r; output %r' % (pattern, bytes(self.tx[-200:])))


class Port:
    """The serial port LnLink reads and writes: writing feeds UART0, reading runs the emulator."""
    def __init__(self, chip):
        self.chip = chip

    def write(self, data):
        self.chip.rx += data
        return len(data)

    @property
    def in_waiting(self):
        return len(self.chip.tx)

    def read(self, n=1):
        for _ in range(20):
            if self.chip.tx or self.chip.rebooted:
                break
            self.chip.run()
        d = bytes(self.chip.tx[:n])
        del self.chip.tx[:n]
        return d


def loader_image():
    """A fresh build when the compiler is found, else the embedded image; and which of the two it is."""
    spec = importlib.util.spec_from_file_location(
        'ln_build', os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'loaders', 'ln882h', 'build.py'))
    build = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(build)
    cc = build.compiler()
    if cc:
        return build.build(cc)[0], 'a fresh build'
    return T.LN_LOADER, 'the image embedded in tlsr_c3.py (no Arm compiler found)'


IMAGE, IMAGE_FROM = loader_image()


def start(rom):
    """A chip with the given ROM hand-over state, run until the loader's start is complete."""
    nor = Nor(size=0x200000, jedec=0xC86515, sr=0x0200)
    chip = Chip(IMAGE, nor, rom)
    m = chip.until(rb'\r\nC3LN 2 init 1 2 3 4 5 ready\r\n')
    assert not chip.violations, chip.violations
    return chip, nor, m


print('random data: seed %d ($LN_TEST_SEED)' % SEED)
print('image: %s, %d bytes' % (IMAGE_FROM, len(IMAGE)))


def flash_work(chip, nor, link, t):
    """Reads and writes long enough to fill the QSPI controller's FIFOs if the loader were too slow for its SPI
    clock: a read of 300 bytes and of 4 k, an erase, a write across a page boundary, the CRC of 4 k and of 128 k."""
    t.baud = 115200
    data = T.lno_read(link, t, 0x1F00, 300, progress=False)
    assert data == bytes(nor.mem[0x1F00:0x1F00 + 300])
    data = T.lno_read(link, t, 0x30000, 4096, progress=False)
    assert data == bytes(nor.mem[0x30000:0x31000])
    T.lno_erase(link, t, 0x10000, 0x11000, progress=False)
    assert nor.mem[0x10000:0x11000] == b'\xff' * 0x1000 and nor.counts['erase4k'] == 1
    img = rand_bytes(300)
    link.call(T.LN_WRITE, struct.pack('<I', 0x10080) + img, timeout=5)
    assert bytes(nor.mem[0x10080:0x10080 + 300]) == img and nor.counts['program'] == 2  # across a page boundary
    assert T.lno_crc(link, 0x10000, 0x1000) == zlib.crc32(bytes(nor.mem[0x10000:0x11000]))
    assert T.lno_crc(link, 0, 0x20000) == zlib.crc32(bytes(nor.mem[:0x20000]))
    assert not chip.violations and not nor.violations, (chip.violations, nor.violations)


# the PLL off: the crystal kept, APB0 undivided (40 MHz); the QSPI clock divided as on the PLL, so that at the slower
# core clock too a byte takes longer on the wire than a turn of the loader's loops
chip, nor, m = start('pll_off')
assert chip.awo[0x10] & 1 == 0 and chip.core_hz() == 40e6 and chip.apb_hz() == 40e6 and chip.q['baudr'] == 16, (
    chip.awo, chip.q)
del chip.tx[:m.end()]
link = T.LnLink(Port(chip))
answer = link.link(5.0)
assert answer == 'C3LN 2 ready' and link.own, answer
t = T.LnTarget()
T.ln_own_info(link, t, answer)
assert (t.info['pll'], t.info['core_hz'], t.info['apb_hz']) == (0, 40000000, 40000000), t.info
flash_work(chip, nor, link, t)
print('ROM hand-over with the PLL off: the crystal kept, APB0 40 MHz, UART0 at 115200, QSPI clock / 16; read, erase, '
      'write, CRC with the FIFOs in time: ok')

# a ROM that leaves a UART divider that fits its clock: its hello comes through at 115200
chip, nor, m = start('fits')
assert chip.tx.startswith(b'\r\nC3LN 2 rom clock\r\n\r\nC3LN 2 init 1'), bytes(chip.tx[:60])
print('ROM hand-over that fits: "rom clock" readable before the loader sets its own clocks: ok')

# what the first real run may have met: the ROM's divider does not fit the clock it hands over with
chip, nor, m = start('misfit')
hello = chip.tx[:chip.tx.find(b'\r\nC3LN 2 init')]
assert hello and set(hello) == {0xFF} and chip.garbled_out == len(hello), bytes(hello)
assert chip.awo[0x10] & 1 and chip.awo[0x70] & 0x1F == 8 and chip.ahb_div == 1 and chip.apb_div == 4, chip.awo
assert (chip.core_hz(), chip.apb_hz(), chip.uart['brr']) == (160e6, 40e6, 5556), (chip.core_hz(), chip.apb_hz())
assert (chip.awo[0x14] >> 8) & 3 == 1 and (chip.awo[0x9C] >> 12) & 7 == 7, chip.awo     # band gap trim, PLL LDO
assert 'uart0 reset' in chip.events and chip.uart['cr1'] == 0x800D and chip.uart['cr2'] == chip.uart['cr3'] == 0
sp = chip.uc.reg_read(A.UC_ARM_REG_SP)
assert 0x20000000 < sp <= 0x20020000, hex(sp)
assert chip.vtor == 0x20000100 and chip.cache == 0 and chip.cmp[0x10] & 2 and chip.cmp[0x18] & 0x20, \
    (hex(chip.vtor), chip.cache, chip.cmp)
assert chip.q['baudr'] == 16 and chip.q['rsd'] == 1
print('ROM hand-over that does not fit: "rom clock" garbled (%d bytes), then PLL 160 MHz, APB0 40 MHz, UART0 reset and '
      'set up (BRR 5556, 8x), banner and all init stages readable at 115200; VTOR 0x20000100, own stack (SP 0x%08x), '
      'cache off, QSPI clock / 16' % (len(hello), sp))
del chip.tx[:m.end()]

# nothing sent: the wait line every 200 ms; garbage at a wrong speed counted as receive errors
chip.until(rb'\r\nC3LN 2 wait rx 0 err 0 ready\r\n', budget=400)
del chip.tx[:]
chip.send_baud = 230400                  # the host's bytes come at the wrong rate
chip.rx += b'version\r\n'
chip.until(rb'C3LN 2 wait rx 0 err [1-9][0-9]* ready\r\n', budget=400)
chip.send_baud = 0
print('no valid line yet: the wait line every 200 ms; bytes at a wrong rate show as receive errors: ok')
del chip.tx[:]

link = T.LnLink(Port(chip))
answer = link.link(5.0)
assert answer == 'C3LN 2 ready' and link.own, answer
t = T.LnTarget()
T.ln_own_info(link, t, answer)
i = t.info
assert (t.flash_id, t.size, i['sr'], t.mac) == (0xC86515, 0x200000, b'\x00\x02\x00', 'C0:F5:A1:02:03:04'), i
assert i['uid'] == nor.uid and i['stage'] == 6 and i['error'] == 0 and i['rx_errors'] >= 1
assert (i['pll'], i['core_hz'], i['apb_hz']) == (1, 160000000, 40000000), i
r = i['regs']
assert (r['uart_brr'], r['uart_cr1'], r['vtor'], r['sp'], r['cache_en'], r['clk_gate'], r['io_en']) == (
    BRR_115200, 0x802D, ROM_VTOR, ROM_SP, 1, 0x410, 0), r
assert (r['clk_sel'], r['pll_ctrl'], r['awo_div'], r['cmp_div'], r['func_sel0'], r['func_en']) == (
    1, 0x8008, 0, 0, 0x03020000, 0x0C), r
assert r['ctrl'] == 0, r                                  # PRIMASK 0, CONTROL 0 as the emulator starts
assert 'APB0 160 MHz' in T.ln_rom_state(r) and '460846 baud' in T.ln_rom_state(r), T.ln_rom_state(r)
print('version and info: id %06x, %d kbytes, MAC %s, the clocks set and the ROM\'s registers reported ("%s")' % (
    t.flash_id, t.size >> 10, t.mac, T.ln_rom_state(r)))
for _ in range(5):
    chip.run()
assert b'wait' not in chip.tx, bytes(chip.tx)
print('after "version": no more wait lines: ok')

flash_work(chip, nor, link, t)
print('read (300 bytes and 4 k), erase, write across a page, CRC (4 k and 128 k): ok')

nor.sr1 = 0x1C
try:
    link.call(T.LN_WRITE, struct.pack('<I', 0x10400) + b'\x12' * 16, timeout=5)
    raise AssertionError('no error')
except T.LnError as e:
    assert e.status == 8 and e.detail == 0x10400, e                  # protected: the read-back differs
back = link.call(T.LN_SRWRITE, b'\x02\x00\x02', timeout=5)
assert back == b'\x00\x02\x00' and nor.sr1 == 0 and nor.counts['srwrite'] == 1, back
print('protected flash: the write is caught by the read-back; status write: ok')

frame = bytearray(T.ln_frame(bytes([T.LN_STATUS, 0x55, 0, 0, 0])))
frame[2] ^= 0x40
link.write(bytes(frame))
body = link._frame(5.0)
assert body[0] == 0xFF and body[2] == 1, body
assert link.call(T.LN_STATUS) == b'\x00\x02\x00'
print('a damaged frame: answered with "CRC wrong", the next one works')

# the speed line right behind a line that is answered: the answer leaves whole at the old speed before the switch
link.buf = b''
link.write(b'\rversion\rbaudrate 1000000\r')
chip.run()
assert chip.events[-1] == ('brr', 640), chip.events                  # 16 * 40 MHz / 1000000
assert bytes(chip.tx) == b'C3LN 2 ready\r\n' and not chip.violations, (bytes(chip.tx), chip.violations)
del chip.tx[:]
chip.host_baud = 1000000                                             # the bridge follows the line
assert link.link(3.0) == 'C3LN 2 ready'
print('baudrate 1000000: divider 640 from the 40 MHz APB0, answering at the new speed')

link.call(T.LN_REBOOT)
for _ in range(20):
    if chip.rebooted:
        break
    chip.run()
assert chip.rebooted
assert not chip.violations and not nor.violations, (chip.violations, nor.violations)
print('reboot through the chip reset: ok')
print('LN882H loader emulation passed')
