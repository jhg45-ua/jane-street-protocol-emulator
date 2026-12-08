from pathlib import Path
from collections import deque
from random import Random
import sys

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import RisingEdge, Timer

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "model"))

from asm import assemble_file
from golden_model import GoldenProtocolEmulator
from isa import (
    CrcMode,
    FIFO_DEPTH,
    FifoMode,
    InMode,
    JmpCond,
    MEM_DEPTH,
    Opcode,
    OutMode,
    PinMode,
    SetDest,
    WaitPol,
    encode_instr,
)

FIRMWARE_DIR = Path(__file__).resolve().parent.parent / "model" / "firmware"


def pad_program(program: list[int]) -> list[int]:
    assert len(program) <= MEM_DEPTH
    return list(program) + [0x0000] * (MEM_DEPTH - len(program))

def push_tx_both(tx_fifo: deque[int], emu: GoldenProtocolEmulator, byte_val: int):
    assert len(tx_fifo) < FIFO_DEPTH
    tx_fifo.append(byte_val & 0xFF)
    assert emu.host_push_tx(byte_val & 0xFF)


def check_core_state(
    dut,
    emu: GoldenProtocolEmulator,
    tx_fifo: deque[int] | None = None,
    rx_fifo: deque[int] | None = None,
    context: str = "",
):
    st = emu.state_snapshot()
    prefix = f"[{context}] " if context else ""
    checks = [
        ("pc", int(dut.pc.value), st["pc"]),
        ("delay_cnt", int(dut.delay_cnt.value), st["delay_cnt"]),
        ("x", int(dut.x.value), st["x"]),
        ("y", int(dut.y.value), st["y"]),
        ("osr", int(dut.osr.value), st["osr"]),
        ("isr", int(dut.isr.value), st["isr"]),
        ("crc", int(dut.crc.value), st["crc"]),
        ("last_in_bit", int(dut.last_in_bit.value), st["last_in_bit"]),
        ("uo_out", int(dut.uo_out.value), st["core_uo_out"]),
        ("uio_out", int(dut.uio_out.value), st["uio_out"]),
        ("uio_oe", int(dut.uio_oe.value), st["uio_oe"]),
    ]
    for name, got, expected in checks:
        assert got == expected, f"{prefix}{name} mismatch: got 0x{got:02X}, expected 0x{expected:02X}"
    if tx_fifo is not None:
        assert list(tx_fifo) == list(emu.tx_fifo), f"{prefix}tx_fifo mismatch: {list(tx_fifo)} != {list(emu.tx_fifo)}"
    if rx_fifo is not None:
        assert list(rx_fifo) == list(emu.rx_fifo), f"{prefix}rx_fifo mismatch: {list(rx_fifo)} != {list(emu.rx_fifo)}"


async def init_core(dut, program: list[int], reset_cycles: int = 2) -> tuple[GoldenProtocolEmulator, list[int]]:
    imem = pad_program(program)
    clock = Clock(dut.clk, 20, unit="ns")
    cocotb.start_soon(clock.start())

    emu = GoldenProtocolEmulator()
    emu.load_program(imem)

    dut.rst_n.value = 0
    dut.run_en.value = 0
    dut.instr.value = imem[0]

    for _ in range(reset_cycles):
        await RisingEdge(dut.clk)
        await Timer(1, unit="ns")
        check_core_state(dut, emu, context="reset")

    dut.rst_n.value = 1
    dut.run_en.value = 1
    dut.uio_in.value = 0xFF
    dut.tx_data.value = 0x00
    dut.tx_empty.value = 1
    dut.rx_full.value = 0
    await Timer(1, unit="ns")
    return emu, imem


async def step_and_compare(
    dut,
    emu: GoldenProtocolEmulator,
    imem: list[int],
    rst_n: int = 1,
    run_en: int = 1,
    uio_in: int = 0xFF,
    tx_fifo: deque[int] | None = None,
    rx_fifo: deque[int] | None = None,
    context: str = "",
):
    dut.rst_n.value = rst_n
    dut.run_en.value = run_en
    dut.instr.value = imem[int(dut.pc.value)]
    dut.uio_in.value = uio_in
    dut.tx_empty.value = 1 if (tx_fifo is None or len(tx_fifo) == 0) else 0
    dut.tx_data.value = tx_fifo[0] if (tx_fifo and len(tx_fifo) > 0) else 0
    dut.rx_full.value = 1 if (rx_fifo is not None and len(rx_fifo) >= FIFO_DEPTH) else 0

    # Esperar 1 ns para que se asiente la lógica combinacional antes del flanco
    await Timer(1, unit="ns")
    pop_req = int(dut.tx_pop.value)
    push_req = int(dut.rx_push.value)
    push_byte = int(dut.rx_data.value)

    # Verificar que exec_active bloquea pulsos falsos en reset, pausa o delay
    if (not rst_n) or (not run_en) or (int(dut.delay_cnt.value) != 0):
        assert pop_req == 0 and push_req == 0, f"[{context}] Pulso FIFO ilegal fuera de exec_active"

    await RisingEdge(dut.clk)
    await Timer(1, unit="ns")

    if not rst_n:
        if tx_fifo is not None:
            tx_fifo.clear()
        if rx_fifo is not None:
            rx_fifo.clear()
        emu.reset()
        emu.load_program(imem)
    else:
        if tx_fifo is not None and pop_req and len(tx_fifo) > 0:
            tx_fifo.popleft()
        if rx_fifo is not None and push_req and len(rx_fifo) < FIFO_DEPTH:
            rx_fifo.append(push_byte)
        if run_en:
            emu.step_core(uio_in=uio_in)

    check_core_state(dut, emu, tx_fifo=tx_fifo, rx_fifo=rx_fifo, context=context)


@cocotb.test()
async def test_reset_and_pause(dut):
    """Synchronous rst_n=0 clears state; run_en=0 freezes state even with valid instructions."""
    prog = [
        encode_instr(Opcode.SET, SetDest.X, operand=15, delay=4),
        encode_instr(Opcode.SET, SetDest.PINS, operand=0x1F, delay=0),
        encode_instr(Opcode.PIN, PinMode.SET, operand=7, delay=0),
        encode_instr(Opcode.JMP, JmpCond.ALWAYS, operand=10, delay=0),
    ]
    emu, imem = await init_core(dut, prog, reset_cycles=3)

    # Execute 2 active cycles so registers become non-zero
    await step_and_compare(dut, emu, imem, rst_n=1, run_en=1, context="active_0")
    await step_and_compare(dut, emu, imem, rst_n=1, run_en=1, context="active_1_delay")

    # Pause for 6 cycles: state must remain frozen
    for idx in range(6):
        await step_and_compare(dut, emu, imem, rst_n=1, run_en=0, context=f"paused_{idx}")

    # Resume and execute remaining delay + next instructions
    for idx in range(6):
        await step_and_compare(dut, emu, imem, rst_n=1, run_en=1, context=f"resumed_{idx}")

    # Synchronous reset clears everything back to zero
    await step_and_compare(dut, emu, imem, rst_n=0, run_en=1, context="mid_reset")


@cocotb.test()
async def test_delay_exact_timing(dut):
    """Verify exact 1 + delay cycle timing for delay=0, delay=3, and delay=31."""
    prog = [
        encode_instr(Opcode.SET, SetDest.X, operand=1, delay=0),   # PC=0: 1 cycle
        encode_instr(Opcode.SET, SetDest.Y, operand=2, delay=3),   # PC=1: 4 cycles
        encode_instr(Opcode.PIN, PinMode.SET, operand=0, delay=31),  # PC=2: 32 cycles
        encode_instr(Opcode.JMP, JmpCond.ALWAYS, operand=0, delay=0),
    ]
    emu, imem = await init_core(dut, prog)

    # PC=0 -> 1 cycle
    await step_and_compare(dut, emu, imem, context="delay0")
    assert int(dut.pc.value) == 1

    # PC=1 (delay=3) -> 4 cycles total
    for c in range(4):
        await step_and_compare(dut, emu, imem, context=f"delay3_c{c}")
        if c < 3:
            assert int(dut.pc.value) == 2
            assert int(dut.delay_cnt.value) == 3 - c
    assert int(dut.delay_cnt.value) == 0

    # PC=2 (delay=31) -> 32 cycles total
    for c in range(32):
        await step_and_compare(dut, emu, imem, context=f"delay31_c{c}")
        if c < 31:
            assert int(dut.pc.value) == 3
            assert int(dut.delay_cnt.value) == 31 - c
    assert int(dut.delay_cnt.value) == 0

    # PC=3 -> JMP ALWAYS back to 0
    await step_and_compare(dut, emu, imem, context="jmp_back")
    assert int(dut.pc.value) == 0


@cocotb.test()
async def test_jmp_loops_and_conditions(dut):
    """Exercise JMP X_NZ, JMP Y_NZ, JMP ALWAYS, and JMP PIN_0 (last_in_bit=0)."""
    prog = [
        encode_instr(Opcode.SET, SetDest.X, operand=3, delay=0),      # 0: X=3
        encode_instr(Opcode.PIN, PinMode.TOG, operand=0, delay=0),    # 1: toggle pin 0
        encode_instr(Opcode.JMP, JmpCond.X_NZ, operand=1, delay=0),   # 2: loop 4 iterations total
        encode_instr(Opcode.SET, SetDest.Y, operand=2, delay=1),      # 3: Y=2 (2 cycles)
        encode_instr(Opcode.PIN, PinMode.TOG, operand=1, delay=0),    # 4: toggle pin 1
        encode_instr(Opcode.JMP, JmpCond.Y_NZ, operand=4, delay=0),   # 5: loop 3 iterations total
        encode_instr(Opcode.JMP, JmpCond.PIN_0, operand=8, delay=0),  # 6: last_in_bit==0 -> jump to 8
        encode_instr(Opcode.SET, SetDest.X, operand=31, delay=0),     # 7: skipped
        encode_instr(Opcode.JMP, JmpCond.ALWAYS, operand=0, delay=0), # 8: restart
    ]
    emu, imem = await init_core(dut, prog)

    for cycle in range(50):
        await step_and_compare(dut, emu, imem, context=f"jmp_c{cycle}")


@cocotb.test()
async def test_set_and_pin_operations(dut):
    """Verify SET PINS/OE preserve [7:5], and PIN CLR/SET/HIZ/TOG including OD safety."""
    prog = [
        # Set upper pins 5, 6, 7 high (and OE=1)
        encode_instr(Opcode.PIN, PinMode.SET, operand=5, delay=0),   # 0
        encode_instr(Opcode.PIN, PinMode.SET, operand=6, delay=0),   # 1
        encode_instr(Opcode.PIN, PinMode.SET, operand=7, delay=0),   # 2
        # SET PINS / OE only overwrite [4:0], preserving [7:5]
        encode_instr(Opcode.SET, SetDest.PINS, operand=0x15, delay=0),  # 3
        encode_instr(Opcode.SET, SetDest.OE, operand=0x0A, delay=0),    # 4
        # PIN CLR, SET, HIZ, TOG on various pins
        encode_instr(Opcode.PIN, PinMode.CLR, operand=0, delay=0),   # 5
        encode_instr(Opcode.PIN, PinMode.TOG, operand=0, delay=0),   # 6 -> 1
        encode_instr(Opcode.PIN, PinMode.TOG, operand=0, delay=0),   # 7 -> 0
        encode_instr(Opcode.PIN, PinMode.SET, operand=3, delay=0),   # 8 -> out=1, oe=1
        encode_instr(Opcode.PIN, PinMode.HIZ, operand=3, delay=0),   # 9 -> out=0, oe=0
        encode_instr(Opcode.PIN, PinMode.HIZ, operand=6, delay=0),   # 10 -> out=0, oe=0
        encode_instr(Opcode.JMP, JmpCond.ALWAYS, operand=11, delay=0),
    ]
    emu, imem = await init_core(dut, prog)

    for step_idx in range(14):
        await step_and_compare(dut, emu, imem, context=f"set_pin_{step_idx}")
        if step_idx == 4:
            # Verify bits [7:5] were preserved across SET PINS and SET OE
            assert (int(dut.uo_out.value) >> 5) == 0b111
            assert (int(dut.uio_out.value) >> 5) == 0b111
            assert (int(dut.uio_oe.value) >> 5) == 0b111
        if step_idx == 9:
            # Verify Open-Drain HIZ safety on pin 3
            assert ((int(dut.uio_out.value) >> 3) & 1) == 0
            assert ((int(dut.uio_oe.value) >> 3) & 1) == 0
        if step_idx == 10:
            # Verify Open-Drain HIZ safety on pin 6
            assert ((int(dut.uio_out.value) >> 6) & 1) == 0
            assert ((int(dut.uio_oe.value) >> 6) & 1) == 0


@cocotb.test()
async def test_randomized_s2_program(dut):
    """200 cycles of a deterministic random S2 program with pauses and mid-stream reset."""
    rng = Random(123)
    s2_ops = [Opcode.JMP, Opcode.SET, Opcode.PIN]
    prog = []
    for _ in range(MEM_DEPTH):
        op = rng.choice(s2_ops)
        submode = rng.randint(0, 3)
        operand = rng.randint(0, 31)
        delay = rng.randint(0, 7)
        prog.append(encode_instr(op, submode=submode, operand=operand, delay=delay))

    emu, imem = await init_core(dut, prog)

    for cycle in range(200):
        rst_n = 0 if cycle in (100, 101) else 1
        run_en = 0 if rng.random() < 0.15 else 1
        await step_and_compare(dut, emu, imem, rst_n=rst_n, run_en=run_en, context=f"rand_{cycle}")

@cocotb.test()
async def test_wait_and_stall_timing(dut):
    """WAIT HIGH/LOW stalls without loading delay_cnt, then applies 1 + delay when met."""
    prog = [
        encode_instr(Opcode.WAIT, WaitPol.HIGH, operand=2, delay=2),  # 0: esperar pin2 == 1
        encode_instr(Opcode.WAIT, WaitPol.LOW,  operand=5, delay=1),  # 1: esperar pin5 == 0
        encode_instr(Opcode.PIN,  PinMode.SET,  operand=0, delay=0),  # 2: marca fin
        encode_instr(Opcode.JMP,  JmpCond.ALWAYS, operand=3, delay=0),
    ]
    emu, imem = await init_core(dut, prog)

    # 3 ciclos en stall (pin2 == 0): PC=0 y delay_cnt=0 siempre
    for c in range(3):
        await step_and_compare(dut, emu, imem, uio_in=0x00, context=f"wait_hi_stall_{c}")
        assert int(dut.pc.value) == 0 and int(dut.delay_cnt.value) == 0

    # pin2 pasa a 1 (y pin5=1 para bloquear la siguiente WAIT LOW) -> avanza + carga delay=2
    await step_and_compare(dut, emu, imem, uio_in=(1 << 2) | (1 << 5), context="wait_hi_pass")
    assert int(dut.pc.value) == 1 and int(dut.delay_cnt.value) == 2

    # 2 ciclos consumiendo delay_cnt
    for c in range(2):
        await step_and_compare(dut, emu, imem, uio_in=(1 << 5), context=f"wait_hi_delay_{c}")

    # 2 ciclos en stall en WAIT LOW (pin5 == 1)
    for c in range(2):
        await step_and_compare(dut, emu, imem, uio_in=(1 << 5), context=f"wait_lo_stall_{c}")
        assert int(dut.pc.value) == 1 and int(dut.delay_cnt.value) == 0

    # pin5 baja a 0 -> avanza a PC=2 con delay=1, luego ejecuta PIN SET 0
    await step_and_compare(dut, emu, imem, uio_in=0x00, context="wait_lo_pass")
    assert int(dut.pc.value) == 2 and int(dut.delay_cnt.value) == 1
    await step_and_compare(dut, emu, imem, uio_in=0x00, context="wait_lo_delay")
    await step_and_compare(dut, emu, imem, uio_in=0x00, context="wait_done_pin")
    assert int(dut.uo_out.value) == 0x01

@cocotb.test()
async def test_out_push_pull_and_open_drain(dut):
    """Exercise OUT LSB/MSB push-pull and open-drain modes plus OD safety invariant."""
    prog = [
        encode_instr(Opcode.PULL, FifoMode.BLOCK, operand=0, delay=0),  # 0: cargar 0xA5
        encode_instr(Opcode.SET,  SetDest.X,      operand=3, delay=0),  # 1: 4 bits LSB PP
        encode_instr(Opcode.OUT,  OutMode.LSB_PIN, operand=0, delay=0), # 2
        encode_instr(Opcode.JMP,  JmpCond.X_NZ,   operand=2, delay=0),  # 3
        encode_instr(Opcode.PULL, FifoMode.BLOCK, operand=0, delay=0),  # 4: cargar 0xC3
        encode_instr(Opcode.SET,  SetDest.X,      operand=3, delay=0),  # 5: 4 bits MSB PP
        encode_instr(Opcode.OUT,  OutMode.MSB_PIN, operand=1, delay=0), # 6
        encode_instr(Opcode.JMP,  JmpCond.X_NZ,   operand=6, delay=0),  # 7
        encode_instr(Opcode.PULL, FifoMode.BLOCK, operand=0, delay=0),  # 8: cargar 0x5A
        encode_instr(Opcode.SET,  SetDest.X,      operand=3, delay=0),  # 9: 4 bits OD LSB
        encode_instr(Opcode.OUT,  OutMode.OD_LSB, operand=2, delay=0),  # 10
        encode_instr(Opcode.JMP,  JmpCond.X_NZ,   operand=10, delay=0), # 11
        encode_instr(Opcode.PULL, FifoMode.BLOCK, operand=0, delay=0),  # 12: cargar 0xA5
        encode_instr(Opcode.SET,  SetDest.X,      operand=3, delay=0),  # 13: 4 bits OD MSB
        encode_instr(Opcode.OUT,  OutMode.OD_MSB, operand=3, delay=0),  # 14
        encode_instr(Opcode.JMP,  JmpCond.X_NZ,   operand=14, delay=0), # 15
        encode_instr(Opcode.JMP,  JmpCond.ALWAYS, operand=16, delay=0), # 16
    ]
    emu, imem = await init_core(dut, prog)
    tx_fifo: deque[int] = deque(maxlen=FIFO_DEPTH)
    for b in (0xA5, 0xC3, 0x5A, 0xA5):
        push_tx_both(tx_fifo, emu, b)

    for c in range(45):
        await step_and_compare(dut, emu, imem, tx_fifo=tx_fifo, context=f"out_c{c}")
        # Pines 2 y 3 son Open-Drain: nunca conducir 1 activo
        assert (int(dut.uio_out.value) & int(dut.uio_oe.value) & 0b1100) == 0

@cocotb.test()
async def test_in_shift_jmp_pin0_and_crc(dut):
    """Verify IN SHIFT_L/R, JMP PIN_0 taken & not-taken, and CRC MOV_OSR/MOV_ISR/RESET."""
    prog = [
        encode_instr(Opcode.IN,  InMode.SHIFT_L,  operand=4, delay=0),   # 0: bit 1
        encode_instr(Opcode.IN,  InMode.SHIFT_L,  operand=4, delay=0),   # 1: bit 0
        encode_instr(Opcode.IN,  InMode.SHIFT_L,  operand=4, delay=0),   # 2: bit 1
        encode_instr(Opcode.JMP, JmpCond.PIN_0,   operand=10, delay=0),  # 3: last=1 -> NO salta
        encode_instr(Opcode.IN,  InMode.SHIFT_R,  operand=4, delay=0),   # 4: bit 0 -> last=0
        encode_instr(Opcode.JMP, JmpCond.PIN_0,   operand=7, delay=0),   # 5: last=0 -> SALTA a 7
        encode_instr(Opcode.SET, SetDest.X,       operand=31, delay=0),  # 6: debe saltarse
        encode_instr(Opcode.CRC, CrcMode.MOV_OSR, operand=0, delay=0),   # 7: osr = crc
        encode_instr(Opcode.CRC, CrcMode.MOV_ISR, operand=0, delay=0),   # 8: isr = crc
        encode_instr(Opcode.CRC, 3,               operand=0, delay=0),   # 9: reservado (no-op)
        encode_instr(Opcode.CRC, CrcMode.RESET,   operand=0, delay=0),   # 10: crc = 0
        encode_instr(Opcode.JMP, JmpCond.ALWAYS,  operand=11, delay=0),  # 11
    ]
    emu, imem = await init_core(dut, prog)
    in_bits = [1, 0, 1, 0, 0, 0, 0, 0, 0, 0]

    for idx, b in enumerate(in_bits):
        await step_and_compare(dut, emu, imem, uio_in=(b << 4), context=f"in_crc_{idx}")

    assert int(dut.x.value) == 0, "PC=6 debería haberse saltado con JMP PIN_0"
    assert int(dut.osr.value) == 0x36 and int(dut.isr.value) == 0x36
    assert int(dut.crc.value) == 0x00

@cocotb.test()
async def test_pull_push_block_and_noblock(dut):
    """Verify PULL/PUSH BLOCK stall+unblock and NOBLOCK fallthrough behavior."""
    prog = [
        encode_instr(Opcode.PULL, FifoMode.NOBLOCK, operand=0, delay=0),  # 0: vacía -> no stall
        encode_instr(Opcode.PULL, FifoMode.BLOCK,   operand=0, delay=2),  # 1: stall hasta dato
        encode_instr(Opcode.IN,   InMode.SHIFT_L,   operand=0, delay=0),  # 2: isr = 0x01
        encode_instr(Opcode.PUSH, FifoMode.NOBLOCK, operand=0, delay=0),  # 3: llena -> no stall
        encode_instr(Opcode.PUSH, FifoMode.BLOCK,   operand=0, delay=1),  # 4: stall hasta hueco
        encode_instr(Opcode.JMP,  JmpCond.ALWAYS,   operand=5, delay=0),  # 5
    ]
    emu, imem = await init_core(dut, prog)
    tx_fifo: deque[int] = deque(maxlen=FIFO_DEPTH)
    rx_fifo: deque[int] = deque(maxlen=FIFO_DEPTH)

    # Pre-llenar RX_FIFO a tope (4 bytes)
    for b in (0x10, 0x20, 0x30, 0x40):
        rx_fifo.append(b)
        emu.rx_fifo.append(b)

    # PC=0: PULL NOBLOCK vacía -> avanza a PC=1
    await step_and_compare(dut, emu, imem, tx_fifo=tx_fifo, rx_fifo=rx_fifo, context="pull_nb")
    assert int(dut.pc.value) == 1

    # PC=1: PULL BLOCK vacía -> 2 ciclos en stall (sin cargar delay)
    for c in range(2):
        await step_and_compare(dut, emu, imem, tx_fifo=tx_fifo, rx_fifo=rx_fifo, context=f"pull_stall_{c}")
        assert int(dut.pc.value) == 1 and int(dut.delay_cnt.value) == 0

    # El host mete 0xDE -> desbloquea PULL BLOCK [2]
    push_tx_both(tx_fifo, emu, 0xDE)
    await step_and_compare(dut, emu, imem, tx_fifo=tx_fifo, rx_fifo=rx_fifo, context="pull_ok")
    assert int(dut.osr.value) == 0xDE and int(dut.delay_cnt.value) == 2

    # 2 ciclos de delay + PC=2 (IN bit=1 -> isr=0x01) + PC=3 (PUSH NOBLOCK con RX llena)
    for c in range(2):
        await step_and_compare(dut, emu, imem, tx_fifo=tx_fifo, rx_fifo=rx_fifo, context=f"pull_del_{c}")
    await step_and_compare(dut, emu, imem, uio_in=0x01, tx_fifo=tx_fifo, rx_fifo=rx_fifo, context="in_for_push")
    await step_and_compare(dut, emu, imem, tx_fifo=tx_fifo, rx_fifo=rx_fifo, context="push_nb")
    assert int(dut.pc.value) == 4 and int(dut.isr.value) == 0x01

    # PC=4: PUSH BLOCK llena -> 2 ciclos en stall
    for c in range(2):
        await step_and_compare(dut, emu, imem, tx_fifo=tx_fifo, rx_fifo=rx_fifo, context=f"push_stall_{c}")
        assert int(dut.pc.value) == 4 and int(dut.delay_cnt.value) == 0

    # El host saca 1 byte de RX_FIFO -> desbloquea PUSH BLOCK [1]
    assert rx_fifo.popleft() == emu.host_pop_rx()
    await step_and_compare(dut, emu, imem, tx_fifo=tx_fifo, rx_fifo=rx_fifo, context="push_ok")
    assert int(dut.isr.value) == 0x00 and rx_fifo[-1] == 0x01 and int(dut.delay_cnt.value) == 1

@cocotb.test()
async def test_cosim_uart_tx(dut):
    """Co-simulate assembled uart_tx.asm cycle-by-cycle and decode UART 8N1 frames."""
    prog = assemble_file(FIRMWARE_DIR / "uart_tx.asm")
    emu, imem = await init_core(dut, prog)
    tx_fifo: deque[int] = deque(maxlen=FIFO_DEPTH)
    payload = [ord("O"), ord("K"), ord("\n")]
    for b in payload:
        push_tx_both(tx_fifo, emu, b)

    tx_trace: list[int] = []
    for c in range(140):
        await step_and_compare(dut, emu, imem, tx_fifo=tx_fifo, context=f"uart_c{c}")
        tx_trace.append(int(dut.uo_out.value) & 1)

    # Decodificar tramas UART 8N1 (4 ciclos/bit, LSB-first)
    decoded: list[int] = []
    i = 0
    while i < len(tx_trace) and tx_trace[i] == 0:
        i += 1
    while i < len(tx_trace):
        if tx_trace[i] == 0:
            s = i + 2
            if s + 9 * 4 >= len(tx_trace):
                break
            assert tx_trace[s] == 0, f"Start bit inválido en ciclo {i}"
            byte_val = sum(tx_trace[s + (b + 1) * 4] << b for b in range(8))
            assert tx_trace[s + 9 * 4] == 1, f"Stop bit inválido en ciclo {i}"
            decoded.append(byte_val)
            i = s + 9 * 4
        else:
            i += 1

    assert decoded == payload, f"UART decodificado {decoded} != {payload}"
    assert len(tx_fifo) == 0

@cocotb.test()
async def test_cosim_spi_master(dut):
    """Co-simulate assembled spi_master.asm (Mode 0 full-duplex, 2 consecutive bytes)."""
    prog = assemble_file(FIRMWARE_DIR / "spi_master.asm")
    emu, imem = await init_core(dut, prog)
    tx_fifo: deque[int] = deque(maxlen=FIFO_DEPTH)
    rx_fifo: deque[int] = deque(maxlen=FIFO_DEPTH)

    tx_bytes = [0xA5, 0x5A]
    slave_bytes = [0x3C, 0xC3]
    for b in tx_bytes:
        push_tx_both(tx_fifo, emu, b)

    mosi_bits: list[int] = []
    mosi_bytes: list[int] = []
    prev_sck = 0
    byte_idx = 0
    bit_idx = 7

    for c in range(140):
        miso_bit = ((slave_bytes[byte_idx] >> bit_idx) & 1) if byte_idx < len(slave_bytes) else 0
        await step_and_compare(
            dut, emu, imem, uio_in=(miso_bit << 3), tx_fifo=tx_fifo, rx_fifo=rx_fifo, context=f"spi_c{c}"
        )
        sck = (int(dut.uo_out.value) >> 0) & 1
        mosi = (int(dut.uo_out.value) >> 1) & 1
        if prev_sck == 0 and sck == 1:
            mosi_bits.append(mosi)
        elif prev_sck == 1 and sck == 0:
            bit_idx -= 1
            if bit_idx < 0:
                mosi_bytes.append(sum(b << (7 - i) for i, b in enumerate(mosi_bits)))
                mosi_bits.clear()
                bit_idx = 7
                byte_idx += 1
        prev_sck = sck

    assert mosi_bytes == tx_bytes, f"MOSI {mosi_bytes} != {tx_bytes}"
    assert list(rx_fifo) == slave_bytes, f"MISO RX_FIFO {list(rx_fifo)} != {slave_bytes}"

@cocotb.test()
async def test_cosim_i2c_master(dut):
    """Co-simulate assembled i2c_master.asm and verify START, byte, ACK, STOP and OD safety."""
    prog = assemble_file(FIRMWARE_DIR / "i2c_master.asm")
    emu, imem = await init_core(dut, prog)
    tx_fifo: deque[int] = deque(maxlen=FIFO_DEPTH)
    addr_byte = 0xA0
    push_tx_both(tx_fifo, emu, addr_byte)

    prev_scl, prev_sda = 1, 1
    seen_start = False
    seen_stop = False
    pending_bit: int | None = None
    sampled_bits: list[int] = []

    for c in range(95):
        slave_ack = 0 if int(dut.pc.value) in (11, 12, 13) else 1
        await step_and_compare(
            dut, emu, imem, uio_in=(slave_ack << 1) | 1, tx_fifo=tx_fifo, context=f"i2c_c{c}"
        )

        # Invariante Open-Drain: nunca conducir '1' activo en SCL (bit 0) ni SDA (bit 1)
        assert (int(dut.uio_out.value) & int(dut.uio_oe.value) & 0b11) == 0, f"Corto OD en ciclo {c}"

        scl_oe = (int(dut.uio_oe.value) >> 0) & 1
        sda_oe = (int(dut.uio_oe.value) >> 1) & 1
        scl_phys = 0 if scl_oe else 1
        sda_phys = 0 if sda_oe else slave_ack

        if prev_scl == 1 and scl_phys == 1 and prev_sda == 1 and sda_phys == 0:
            seen_start = True
        elif seen_start and not seen_stop:
            if prev_scl == 0 and scl_phys == 1:
                pending_bit = sda_phys
            elif prev_scl == 1 and scl_phys == 0 and pending_bit is not None:
                sampled_bits.append(pending_bit)
                pending_bit = None
            elif scl_phys == 1 and prev_sda == 0 and sda_phys == 1:
                seen_stop = True
                pending_bit = None

        prev_scl, prev_sda = scl_phys, sda_phys

    assert seen_start and seen_stop, "Faltó condición START o STOP en el bus I2C"
    assert len(sampled_bits) == 9, f"Esperados 9 pulsos SCL (8 bits + ACK), vistos {len(sampled_bits)}"
    rx_byte = sum(b << (7 - i) for i, b in enumerate(sampled_bits[:8]))
    assert rx_byte == addr_byte, f"Byte I2C en bus 0x{rx_byte:02X} != 0x{addr_byte:02X}"
    assert sampled_bits[8] == 0 and (int(dut.isr.value) & 1) == 0, "ACK del esclavo no detectado"

@cocotb.test()
async def test_randomized_full_isa_program(dut):
    """300 cycles of random full-ISA instructions with FIFO traffic, uio_in, pauses and reset."""
    rng = Random(2026)
    all_ops = [
        Opcode.JMP, Opcode.WAIT, Opcode.SET, Opcode.PIN,
        Opcode.OUT, Opcode.IN, Opcode.PULL, Opcode.PUSH, Opcode.CRC, 0x9,
    ]
    prog = [
        encode_instr(rng.choice(all_ops), submode=rng.randint(0, 3), operand=rng.randint(0, 31), delay=rng.randint(0, 3))
        for _ in range(MEM_DEPTH)
    ]
    emu, imem = await init_core(dut, prog)
    tx_fifo: deque[int] = deque(maxlen=FIFO_DEPTH)
    rx_fifo: deque[int] = deque(maxlen=FIFO_DEPTH)

    for c in range(300):
        rst_n = 0 if c in (150, 151) else 1
        run_en = 0 if rng.random() < 0.12 else 1
        uio_in = rng.randint(0, 0xFF)
        if rst_n:
            if len(tx_fifo) < FIFO_DEPTH and rng.random() < 0.25:
                push_tx_both(tx_fifo, emu, rng.randint(0, 0xFF))
            if len(rx_fifo) > 0 and rng.random() < 0.25:
                assert rx_fifo.popleft() == emu.host_pop_rx()
        await step_and_compare(
            dut, emu, imem, rst_n=rst_n, run_en=run_en, uio_in=uio_in,
            tx_fifo=tx_fifo, rx_fifo=rx_fifo, context=f"full_rand_{c}",
        )
