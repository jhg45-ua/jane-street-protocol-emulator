# SPDX-FileCopyrightText: © 2024 Tiny Tapeout
# SPDX-License-Identifier: Apache-2.0

# SPDX-FileCopyrightText: © 2026 Julián Hinojosa Gil
# SPDX-License-Identifier: Apache-2.0

from pathlib import Path
from random import Random
import sys

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import RisingEdge, Timer

ROOT_DIR = Path(__file__).resolve().parent.parent
FIRMWARE_DIR = ROOT_DIR / "model" / "firmware"
sys.path.insert(0, str(ROOT_DIR / "model"))

from asm import assemble_file
from golden_model import GoldenProtocolEmulator
from isa import JmpCond, Opcode, PinMode, WaitPol, encode_instr, pack_ui_in


def check_pins(dut, emu: GoldenProtocolEmulator, context: str = ""):
    """Compara SOLO los pines externos del ASIC contra el Golden Model (apto para GLS)."""
    st = emu.state_snapshot()
    prefix = f"[{context}] " if context else ""
    for name, got, expected in (
        ("uo_out", int(dut.uo_out.value), st["uo_out"]),
        ("uio_out", int(dut.uio_out.value), st["uio_out"]),
        ("uio_oe", int(dut.uio_oe.value), st["uio_oe"]),
    ):
        assert got == expected, (
            f"{prefix}{name} mismatch en ciclo {st['cycle']}: "
            f"RTL=0x{got:02X}, Golden=0x{expected:02X}"
        )


async def init_chip(dut, reset_cycles: int = 3) -> GoldenProtocolEmulator:
    """Arranca reloj a 50 MHz (20 ns) y aplica reset síncrono en el top del ASIC."""
    clock = Clock(dut.clk, 20, unit="ns")
    cocotb.start_soon(clock.start())

    dut.ena.value = 1
    dut.ui_in.value = 0
    dut.uio_in.value = 0
    dut.rst_n.value = 0

    emu = GoldenProtocolEmulator()
    for _ in range(reset_cycles):
        await RisingEdge(dut.clk)
        await Timer(1, unit="ns")
        check_pins(dut, emu, context="reset")

    dut.rst_n.value = 1
    await Timer(1, unit="ns")
    return emu


async def step_pins(
    dut,
    emu: GoldenProtocolEmulator,
    ui_in: int = 0x00,
    uio_in: int = 0xFF,
    context: str = "",
) -> dict:
    """Aplica ui_in/uio_in, avanza 1 flanco de reloj y verifica equivalencia de pines."""
    dut.ui_in.value = ui_in & 0xFF
    dut.uio_in.value = uio_in & 0xFF
    await RisingEdge(dut.clk)
    await Timer(1, unit="ns")

    st = emu.step(ui_in=ui_in, uio_in=uio_in)
    check_pins(dut, emu, context=context)
    return st


async def send_nibble_pins(
    dut, emu: GoldenProtocolEmulator, nib: int, run_en: int = 0, uio_in: int = 0xFF
) -> list[dict]:
    """Envía 1 nibble por WR_STB (1 ciclo alto + 1 ciclo bajo) devolviendo las trazas."""
    s1 = await step_pins(dut, emu, pack_ui_in(wr_stb=1, run_en=run_en, host_nib=nib), uio_in)
    s2 = await step_pins(dut, emu, pack_ui_in(wr_stb=0, run_en=run_en, host_nib=nib), uio_in)
    return [s1, s2]


async def upload_program_pins(dut, emu: GoldenProtocolEmulator, prog: list[int]):
    """Carga un programa en IMEM nibble a nibble (MSB-first) con RUN_EN=0."""
    for word in prog:
        for shift in (12, 8, 4, 0):
            await send_nibble_pins(dut, emu, (word >> shift) & 0xF, run_en=0)
    # 3 ciclos en reposo para vaciar el sincronizador 2-FF + captura del último nibble
    for _ in range(3):
        await step_pins(dut, emu, pack_ui_in(run_en=0))


async def push_tx_byte_pins(
    dut, emu: GoldenProtocolEmulator, byte_val: int, uio_in: int = 0xFF
) -> list[dict]:
    """Empuja 1 byte a TX_FIFO en 2 nibbles (MSB-first) con RUN_EN=1."""
    trace = []
    trace.extend(await send_nibble_pins(dut, emu, (byte_val >> 4) & 0xF, run_en=1, uio_in=uio_in))
    trace.extend(await send_nibble_pins(dut, emu, byte_val & 0xF, run_en=1, uio_in=uio_in))
    return trace


def decode_uart_8n1(trace: list[int], bit_cycles: int = 4) -> list[int]:
    """Decodifica tramas UART 8N1 (LSB-first) muestreando el centro de cada bit."""
    decoded = []
    i = 0
    while i < len(trace) and trace[i] == 0:
        i += 1
    while i < len(trace):
        if trace[i] == 0:
            start_sample = i + bit_cycles // 2
            if start_sample + 9 * bit_cycles >= len(trace):
                break
            assert trace[start_sample] == 0
            byte_val = 0
            for bit_idx in range(8):
                b = trace[start_sample + (bit_idx + 1) * bit_cycles]
                byte_val |= b << bit_idx
            assert trace[start_sample + 9 * bit_cycles] == 1
            decoded.append(byte_val)
            i = start_sample + 9 * bit_cycles
        else:
            i += 1
    return decoded

@cocotb.test()
async def test_bist_pin_level(dut):
    """Con BIST_EN=1 tras reset, el ASIC emite 'OK\\n' por UART coincidiendo ciclo a ciclo."""
    emu = await init_chip(dut)
    bist_ui = pack_ui_in(bist_en=1, run_en=0)

    uo_trace = []
    uio_trace = []
    for c in range(160):
        st = await step_pins(dut, emu, ui_in=bist_ui, context=f"bist_c{c}")
        uo_trace.append(st["uo_out"] & 1)
        uio_trace.append(st["uio_out"] & 1)

    assert decode_uart_8n1(uo_trace) == [ord("O"), ord("K"), ord("\n")]
    assert decode_uart_8n1(uio_trace) == [ord("O"), ord("K"), ord("\n")]

    # Al bajar BIST_EN=0 (con RUN_EN=0), uo_out vuelve a exponer la cabeza de RX_FIFO (0x00)
    for _ in range(3):
        st = await step_pins(dut, emu, ui_in=pack_ui_in(bist_en=0, run_en=0), context="bist_off")
    assert st["uo_out"] == 0x00


@cocotb.test()
async def test_2ff_sync_latency_and_imem_load(dut):
    """Carga un mini-programa por nibbles y verifica la latencia exacta 2-FF en ui_in y uio_in."""
    emu = await init_chip(dut)
    prog = [
        encode_instr(Opcode.WAIT, WaitPol.HIGH, operand=0, delay=0),  # 0: esperar uio_in[0]==1
        encode_instr(Opcode.PIN, PinMode.SET, operand=1, delay=0),    # 1: subir pin 1
        encode_instr(Opcode.JMP, JmpCond.ALWAYS, operand=2, delay=0), # 2: bucle fin
    ]
    await upload_program_pins(dut, emu, prog)

    run_ui = pack_ui_in(run_en=1)
    # Ciclos 1-2: RUN_EN cruza 2-FF; ciclos 3-4: uio_in[0]=1 cruza 2-FF; ciclo 5: WAIT pasa
    for c, uio_val in enumerate((0x00, 0x00, 0x01, 0x01, 0x01), start=1):
        st = await step_pins(dut, emu, ui_in=run_ui, uio_in=uio_val, context=f"sync_c{c}")
        assert st["uo_out"] == 0x00

    # Ciclo 6: ejecuta PIN SET 1 -> pin 1 activo en uo_out y uio_out
    st = await step_pins(dut, emu, ui_in=run_ui, uio_in=0x01, context="sync_c6")
    assert (st["uo_out"] & 0x02) == 0x02
    assert (st["uio_out"] & 0x02) == 0x02 and (st["uio_oe"] & 0x02) == 0x02


@cocotb.test()
async def test_cosim_uart_tx_pins(dut):
    """Carga uart_tx.asm por nibbles, envía 'JS\\n' por TX_FIFO y decodifica la trama UART."""
    emu = await init_chip(dut)
    prog = assemble_file(FIRMWARE_DIR / "uart_tx.asm")
    await upload_program_pins(dut, emu, prog)

    trace = []
    for ch in (ord("J"), ord("S"), ord("\n")):
        trace.extend(await push_tx_byte_pins(dut, emu, ch))

    for c in range(150):
        trace.append(await step_pins(dut, emu, ui_in=pack_ui_in(run_en=1), context=f"uart_c{c}"))

    uo_bits = [st["uo_out"] & 1 for st in trace]
    uio_bits = [st["uio_out"] & 1 for st in trace]
    assert decode_uart_8n1(uo_bits) == [ord("J"), ord("S"), ord("\n")]
    assert decode_uart_8n1(uio_bits) == [ord("J"), ord("S"), ord("\n")]

@cocotb.test()
async def test_cosim_spi_master_pins(dut):
    """Carga spi_master.asm por nibbles, intercambia 0xA5/0x3C y lee RX_FIFO en uo_out."""
    emu = await init_chip(dut)
    prog = assemble_file(FIRMWARE_DIR / "spi_master.asm")
    await upload_program_pins(dut, emu, prog)
    await push_tx_byte_pins(dut, emu, 0xA5)

    slave_response = 0x3C
    mosi_captured = []
    prev_sck = 0
    slave_bit_idx = 7

    for c in range(85):
        miso_bit = (slave_response >> max(slave_bit_idx, 0)) & 1
        st = await step_pins(
            dut, emu, ui_in=pack_ui_in(run_en=1), uio_in=(miso_bit << 3), context=f"spi_c{c}"
        )
        sck = (st["uio_out"] >> 0) & 1
        mosi = (st["uio_out"] >> 1) & 1
        if prev_sck == 0 and sck == 1:
            mosi_captured.append(mosi)
        elif prev_sck == 1 and sck == 0:
            slave_bit_idx -= 1
        prev_sck = sck

    received_by_slave = sum(b << (7 - i) for i, b in enumerate(mosi_captured))
    assert received_by_slave == 0xA5, f"MOSI recibido 0x{received_by_slave:02X} != 0xA5"

    # Pausar el núcleo (RUN_EN=0): tras cruzar 2-FF, uo_out expone la cabeza de RX_FIFO (0x3C)
    for c in range(3):
        st = await step_pins(dut, emu, ui_in=pack_ui_in(run_en=0), context=f"spi_pause_{c}")
    assert st["uo_out"] == slave_response, f"RX_FIFO en uo_out 0x{st['uo_out']:02X} != 0x3C"

    # Extraer el byte con un flanco de subida de RX_POP -> RX_FIFO queda vacía (0x00)
    await step_pins(dut, emu, ui_in=pack_ui_in(run_en=0, rx_pop=1), context="spi_rx_pop_hi")
    await step_pins(dut, emu, ui_in=pack_ui_in(run_en=0, rx_pop=0), context="spi_rx_pop_lo1")
    st = await step_pins(dut, emu, ui_in=pack_ui_in(run_en=0, rx_pop=0), context="spi_rx_pop_lo2")
    assert st["uo_out"] == 0x00


@cocotb.test()
async def test_cosim_i2c_master_pins(dut):
    """Carga i2c_master.asm por nibbles, verifica ACK/NACK, seguridad Open-Drain y equivalencia."""
    emu = await init_chip(dut)
    prog = assemble_file(FIRMWARE_DIR / "i2c_master.asm")
    await upload_program_pins(dut, emu, prog)
    await push_tx_byte_pins(dut, emu, 0xA0)
    await push_tx_byte_pins(dut, emu, 0x55)

    ack_samples = []
    seen_stop = False
    for c in range(190):
        # Transacción 1: esclavo responde ACK (0); Transacción 2: NACK (1)
        slave_ack_low = 0 if (c < 95 and emu.pc in (11, 12)) else 1
        st = await step_pins(
            dut,
            emu,
            ui_in=pack_ui_in(run_en=1),
            uio_in=(slave_ack_low << 1) | 1,
            context=f"i2c_c{c}",
        )
        # Invariante físico Open-Drain directo sobre los pines externos del DUT
        assert (int(dut.uio_out.value) & int(dut.uio_oe.value) & 0b11) == 0, (
            f"¡Cortocircuito Open-Drain en ciclo {c}!"
        )
        if st["pc"] == 13 and st["delay_cnt"] == 1:
            ack_samples.append(st["isr"] & 1)
        if st["pc"] == 17:
            seen_stop = True

    assert seen_stop, "I2C no llegó a STOP"
    assert ack_samples == [0, 1], f"Esperado [ACK=0, NACK=1], obtenido {ack_samples}"


@cocotb.test()
async def test_randomized_pin_level_traffic(dut):
    """250 ciclos aleatorios de ui_in/uio_in (cambios de RUN_EN, WR_STB, RX_POP) sobre el ASIC."""
    emu = await init_chip(dut)
    prog = assemble_file(FIRMWARE_DIR / "spi_master.asm")
    await upload_program_pins(dut, emu, prog)

    rng = Random(2026)
    run_en = 1
    for c in range(250):
        # Cambia RUN_EN con probabilidad 15 % para estresar el mux uo_out y el reset de nib_cnt
        if rng.random() < 0.15:
            run_en ^= 1
        ui_val = pack_ui_in(
            wr_stb=rng.randint(0, 1),
            run_en=run_en,
            bist_en=0,
            rx_pop=rng.randint(0, 1),
            host_nib=rng.randint(0, 15),
        )
        uio_val = rng.randint(0, 255)
        await step_pins(dut, emu, ui_in=ui_val, uio_in=uio_val, context=f"rand_c{c}")