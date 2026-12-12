# SPDX-FileCopyrightText: © 2026 Julián Hinojosa Gil
# SPDX-License-Identifier: Apache-2.0

"""
Batería de Verificación Aleatoria con Restricciones (CRV) y Cobertura Funcional
para el ASIC completo (tt_um_jhg45_ua_proto_emu) contra GoldenProtocolEmulator.
"""

from collections import defaultdict
import os
from pathlib import Path
from random import Random
import sys

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import RisingEdge, Timer

ROOT_DIR = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT_DIR / "model"))

from golden_model import GoldenProtocolEmulator
from isa import (
    BIST_PROGRAM,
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
    UI_BIST_EN_BIT,
    UI_HOST_NIB_MASK,
    UI_RUN_EN_BIT,
    UI_RX_POP_BIT,
    UI_WR_STB_BIT,
    WaitPol,
    decode_instr,
    encode_instr,
    pack_ui_in,
)

CRV_SEED = int(os.environ.get("CRV_SEED", "202612"))

# Todos los submodos válidos por opcode para medir cobertura al 100 %
REQUIRED_ISA_BINS = (
    "JMP:ALWAYS",
    "JMP:X_NZ:taken",
    "JMP:X_NZ:not_taken",
    "JMP:Y_NZ:taken",
    "JMP:Y_NZ:not_taken",
    "JMP:PIN_0:taken",
    "JMP:PIN_0:not_taken",
    "WAIT:LOW:pass",
    "WAIT:LOW:stall",
    "WAIT:HIGH:pass",
    "WAIT:HIGH:stall",
    "SET:X",
    "SET:Y",
    "SET:PINS",
    "SET:OE",
    "PIN:CLR",
    "PIN:SET",
    "PIN:HIZ",
    "PIN:TOG",
    "OUT:LSB_PIN",
    "OUT:MSB_PIN",
    "OUT:OD_LSB",
    "OUT:OD_MSB",
    "IN:SHIFT_L",
    "IN:SHIFT_R",
    "PULL:BLOCK:pass",
    "PULL:BLOCK:stall",
    "PULL:NOBLOCK:nonempty",
    "PULL:NOBLOCK:empty",
    "PUSH:BLOCK:pass",
    "PUSH:BLOCK:stall",
    "PUSH:NOBLOCK:nonfull",
    "PUSH:NOBLOCK:full",
    "CRC:MOV_OSR",
    "CRC:MOV_ISR",
    "CRC:RESET",
    "RESERVED:0x9-0xF",
)

REQUIRED_DELAY_BINS = (
    "DELAY:0",
    "DELAY:1-30",
    "DELAY:31",
)

REQUIRED_CORNER_BINS = (
    "CORNER:reset_during_delay",
    "CORNER:pause_during_delay",
    "CORNER:tx_fifo_full",
    "CORNER:rx_fifo_full",
    "CORNER:tx_push_while_full",
    "CORNER:rx_pop_while_empty",
    "CORNER:tx_simul_push_pop",
    "CORNER:nib_cnt_aborted_by_run_en",
    "CORNER:imem_addr_wrap",
)


class CoverageModel:
    """Recolector de cobertura funcional sobre eventos pre-flanco de ciclo exacto."""

    def __init__(self):
        self.counts: dict[str, int] = defaultdict(int)
        self.total_cycles = 0
        self.executed_instrs = 0

    def sample_pre_edge(
        self,
        emu: GoldenProtocolEmulator,
        rst_n: int,
    ):
        self.total_cycles += 1

        wr_stb = (emu.ui_sync2 >> UI_WR_STB_BIT) & 1
        run_en = (emu.ui_sync2 >> UI_RUN_EN_BIT) & 1
        bist_en = (emu.ui_sync2 >> UI_BIST_EN_BIT) & 1
        rx_pop = (emu.ui_sync2 >> UI_RX_POP_BIT) & 1

        wr_rising = bool(wr_stb and not emu.wr_stb_prev)
        rx_pop_rising = bool(rx_pop and not emu.rx_pop_prev)
        run_en_changed = run_en != emu.run_en_prev
        effective_run = bool(run_en or bist_en)
        eff_nib_cnt = 0 if run_en_changed else emu.nib_cnt

        if not rst_n:
            if emu.delay_cnt > 0:
                self.counts["CORNER:reset_during_delay"] += 1
            return

        # Cobertura de esquinas host / FIFOs
        tx_full = len(emu.tx_fifo) >= FIFO_DEPTH
        rx_full = len(emu.rx_fifo) >= FIFO_DEPTH
        rx_empty = len(emu.rx_fifo) == 0

        if tx_full:
            self.counts["CORNER:tx_fifo_full"] += 1
        if rx_full:
            self.counts["CORNER:rx_fifo_full"] += 1

        if run_en_changed and emu.nib_cnt != 0:
            self.counts["CORNER:nib_cnt_aborted_by_run_en"] += 1

        if not bist_en and not run_en and wr_rising and eff_nib_cnt == 3 and emu.imem_addr == 31:
            self.counts["CORNER:imem_addr_wrap"] += 1

        host_tx_push_try = not bist_en and run_en and wr_rising and (eff_nib_cnt != 0)
        bist_push_try = bool(bist_en and emu.bist_idx < 3)
        if host_tx_push_try and tx_full:
            self.counts["CORNER:tx_push_while_full"] += 1
        if not bist_en and not run_en and rx_pop_rising and rx_empty:
            self.counts["CORNER:rx_pop_while_empty"] += 1

        if not effective_run:
            if emu.delay_cnt > 0:
                self.counts["CORNER:pause_during_delay"] += 1
            return

        if emu.delay_cnt > 0:
            return

        # Núcleo ejecuta instrucción en este flanco
        instr = BIST_PROGRAM[emu.pc & 0x7] if bist_en else emu.imem[emu.pc]
        opcode, delay, submode, operand = decode_instr(instr)
        pin_idx = operand & 0x7
        sampled_pin = (emu.uio_sync2 >> pin_idx) & 1

        core_tx_pop = (opcode == Opcode.PULL) and (len(emu.tx_fifo) > 0)
        any_tx_push = (bist_push_try or host_tx_push_try) and (not tx_full)
        if core_tx_pop and any_tx_push:
            self.counts["CORNER:tx_simul_push_pop"] += 1

        # Bines de delay
        if delay == 0:
            self.counts["DELAY:0"] += 1
        elif delay == 31:
            self.counts["DELAY:31"] += 1
        else:
            self.counts["DELAY:1-30"] += 1

        self.executed_instrs += 1

        # Bines de ISA y bifurcaciones / stalls
        if opcode == Opcode.JMP:
            if submode == JmpCond.ALWAYS:
                self.counts["JMP:ALWAYS"] += 1
            elif submode == JmpCond.X_NZ:
                self.counts["JMP:X_NZ:taken" if emu.x != 0 else "JMP:X_NZ:not_taken"] += 1
            elif submode == JmpCond.Y_NZ:
                self.counts["JMP:Y_NZ:taken" if emu.y != 0 else "JMP:Y_NZ:not_taken"] += 1
            else:
                self.counts["JMP:PIN_0:taken" if emu.last_in_bit == 0 else "JMP:PIN_0:not_taken"] += 1
        elif opcode == Opcode.WAIT:
            pol = 1 if submode == WaitPol.HIGH else 0
            pol_name = "HIGH" if pol else "LOW"
            outcome = "pass" if sampled_pin == pol else "stall"
            self.counts[f"WAIT:{pol_name}:{outcome}"] += 1
        elif opcode == Opcode.SET:
            names = {SetDest.X: "X", SetDest.Y: "Y", SetDest.PINS: "PINS", SetDest.OE: "OE"}
            self.counts[f"SET:{names[submode]}"] += 1
        elif opcode == Opcode.PIN:
            names = {PinMode.CLR: "CLR", PinMode.SET: "SET", PinMode.HIZ: "HIZ", PinMode.TOG: "TOG"}
            self.counts[f"PIN:{names[submode]}"] += 1
        elif opcode == Opcode.OUT:
            names = {
                OutMode.LSB_PIN: "LSB_PIN",
                OutMode.MSB_PIN: "MSB_PIN",
                OutMode.OD_LSB: "OD_LSB",
                OutMode.OD_MSB: "OD_MSB",
            }
            self.counts[f"OUT:{names[submode]}"] += 1
        elif opcode == Opcode.IN:
            name = "SHIFT_L" if submode == InMode.SHIFT_L else "SHIFT_R"
            self.counts[f"IN:{name}"] += 1
        elif opcode == Opcode.PULL:
            empty = len(emu.tx_fifo) == 0
            if submode == FifoMode.BLOCK:
                self.counts["PULL:BLOCK:stall" if empty else "PULL:BLOCK:pass"] += 1
            else:
                self.counts["PULL:NOBLOCK:empty" if empty else "PULL:NOBLOCK:nonempty"] += 1
        elif opcode == Opcode.PUSH:
            full = len(emu.rx_fifo) >= FIFO_DEPTH
            if submode == FifoMode.BLOCK:
                self.counts["PUSH:BLOCK:stall" if full else "PUSH:BLOCK:pass"] += 1
            else:
                self.counts["PUSH:NOBLOCK:full" if full else "PUSH:NOBLOCK:nonfull"] += 1
        elif opcode == Opcode.CRC:
            if submode == CrcMode.MOV_OSR:
                self.counts["CRC:MOV_OSR"] += 1
            elif submode == CrcMode.MOV_ISR:
                self.counts["CRC:MOV_ISR"] += 1
            elif submode == CrcMode.RESET:
                self.counts["CRC:RESET"] += 1
            else:
                self.counts["CRC:RESERVED"] += 1
        else:
            self.counts["RESERVED:0x9-0xF"] += 1

    def report_and_assert(self, log, required_bins: tuple[str, ...], title: str):
        missing = [b for b in required_bins if self.counts[b] == 0]
        hit = len(required_bins) - len(missing)
        pct = (100.0 * hit) / len(required_bins) if required_bins else 100.0
        log.info(
            f"[CRV {title}] ciclos={self.total_cycles}, instr_exec={self.executed_instrs}, "
            f"cobertura={hit}/{len(required_bins)} ({pct:.1f}%)"
        )
        for b in required_bins:
            log.info(f"  - {b:<32s}: {self.counts[b]}")
        assert not missing, f"[{title}] Bines de cobertura sin cubrir: {missing}"


def check_full_state(dut, emu: GoldenProtocolEmulator, context: str = ""):
    """Compara pines externos y los 16 registros arquitecturales internos contra el Golden Model."""
    st = emu.state_snapshot()
    top = dut.user_project
    prefix = f"[{context}] " if context else ""
    checks = (
        ("uo_out", int(dut.uo_out.value), st["uo_out"]),
        ("uio_out", int(dut.uio_out.value), st["uio_out"]),
        ("uio_oe", int(dut.uio_oe.value), st["uio_oe"]),
        ("u_core.pc", int(top.u_core.pc.value), st["pc"]),
        ("u_core.delay_cnt", int(top.u_core.delay_cnt.value), st["delay_cnt"]),
        ("u_core.osr", int(top.u_core.osr.value), st["osr"]),
        ("u_core.isr", int(top.u_core.isr.value), st["isr"]),
        ("u_core.x", int(top.u_core.x.value), st["x"]),
        ("u_core.y", int(top.u_core.y.value), st["y"]),
        ("u_core.crc", int(top.u_core.crc.value), st["crc"]),
        ("u_core.last_in_bit", int(top.u_core.last_in_bit.value), st["last_in_bit"]),
        ("u_core.uo_out", int(top.u_core.uo_out.value), st["core_uo_out"]),
        ("u_tx_fifo.count", int(top.u_tx_fifo.count.value), st["tx_fifo_len"]),
        ("u_rx_fifo.count", int(top.u_rx_fifo.count.value), st["rx_fifo_len"]),
        ("u_host.imem_addr", int(top.u_host.imem_addr.value), st["imem_addr"]),
        ("u_host.nib_cnt", int(top.u_host.nib_cnt.value), st["nib_cnt"]),
        ("u_host.bist_idx", int(top.u_host.bist_idx.value), st["bist_idx"]),
        ("ui_sync2", int(top.ui_sync2.value), st["ui_sync2"]),
        ("uio_sync2", int(top.uio_sync2.value), st["uio_sync2"]),
    )
    for name, got, expected in checks:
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
    check_full_state(dut, emu, context="init_reset")

    dut.rst_n.value = 1
    await Timer(1, unit="ns")
    return emu


async def step_chip(
    dut,
    emu: GoldenProtocolEmulator,
    cov: CoverageModel | None = None,
    rst_n: int = 1,
    ui_in: int = 0x00,
    uio_in: int = 0xFF,
    context: str = "",
) -> dict:
    """Avanza 1 ciclo de reloj con soporte de rst_n dinámico y verificación completa."""
    if cov is not None:
        cov.sample_pre_edge(emu, rst_n=rst_n)

    dut.rst_n.value = rst_n & 1
    dut.ui_in.value = ui_in & 0xFF
    dut.uio_in.value = uio_in & 0xFF
    await RisingEdge(dut.clk)
    await Timer(1, unit="ns")

    if rst_n == 0:
        emu.reset()
        st = emu.state_snapshot()
    else:
        st = emu.step(ui_in=ui_in, uio_in=uio_in)

    check_full_state(dut, emu, context=context)
    return st


async def upload_program_pins(
    dut,
    emu: GoldenProtocolEmulator,
    prog: list[int],
    cov: CoverageModel | None = None,
    flush_sync: bool = True,
):
    """Carga instrucciones en IMEM nibble a nibble (MSB-first) con RUN_EN=0."""
    for word in prog:
        for shift in (12, 8, 4, 0):
            nib = (word >> shift) & 0xF
            await step_chip(dut, emu, cov=cov, ui_in=pack_ui_in(wr_stb=1, run_en=0, host_nib=nib))
            await step_chip(dut, emu, cov=cov, ui_in=pack_ui_in(wr_stb=0, run_en=0, host_nib=nib))
    if flush_sync:
        for _ in range(3):
            await step_chip(dut, emu, cov=cov, ui_in=pack_ui_in(run_en=0))


def _pick_delay(rng: Random, allow_max: bool = True) -> int:
    r = rng.random()
    if r < 0.60:
        return 0
    if allow_max and r > 0.92:
        return 31
    return rng.randint(1, 12)


def gen_constrained_isa_program(rng: Random, open_drain_only: bool = False) -> list[int]:
    """Genera un programa de 32 palabras válido mediante pesos y restricciones de ISA."""
    prog = []
    if open_drain_only:
        op_choices = [
            Opcode.JMP,
            Opcode.WAIT,
            Opcode.SET,
            Opcode.PIN,
            Opcode.OUT,
            Opcode.IN,
            Opcode.PULL,
            Opcode.PUSH,
            Opcode.CRC,
        ]
    else:
        op_choices = [
            Opcode.JMP,
            Opcode.WAIT,
            Opcode.SET,
            Opcode.PIN,
            Opcode.OUT,
            Opcode.IN,
            Opcode.PULL,
            Opcode.PUSH,
            Opcode.CRC,
            0x9,
        ]

    for idx in range(MEM_DEPTH):
        op = rng.choice(op_choices)
        delay = _pick_delay(rng, allow_max=not open_drain_only)

        if op == Opcode.JMP:
            sub = rng.randint(0, 3)
            arg = rng.randint(0, MEM_DEPTH - 1)
            if arg == idx:
                arg = (idx + 1) % MEM_DEPTH
        elif op == Opcode.WAIT:
            sub = rng.choice((WaitPol.LOW, WaitPol.HIGH))
            arg = rng.randint(0, 7)
        elif op == Opcode.SET:
            if open_drain_only:
                sub = rng.choice((SetDest.X, SetDest.Y, SetDest.OE))
            else:
                sub = rng.randint(0, 3)
            if sub in (SetDest.X, SetDest.Y):
                arg = 0 if rng.random() < 0.20 else rng.randint(1, 4)
            else:
                arg = rng.randint(0, 31)
        elif op == Opcode.PIN:
            sub = rng.choice((PinMode.CLR, PinMode.HIZ)) if open_drain_only else rng.randint(0, 3)
            arg = rng.randint(0, 7)
        elif op == Opcode.OUT:
            sub = rng.choice((OutMode.OD_LSB, OutMode.OD_MSB)) if open_drain_only else rng.randint(0, 3)
            arg = rng.randint(0, 7)
        elif op == Opcode.IN:
            sub = rng.choice((InMode.SHIFT_L, InMode.SHIFT_R))
            arg = rng.randint(0, 7)
        elif op in (Opcode.PULL, Opcode.PUSH):
            sub = rng.choice((FifoMode.BLOCK, FifoMode.NOBLOCK))
            arg = 0
        elif op == Opcode.CRC:
            sub = rng.choice((CrcMode.MOV_OSR, CrcMode.MOV_ISR, CrcMode.RESET))
            arg = 0
        else:
            op = rng.randint(0x9, 0xF)
            sub = rng.randint(0, 3)
            arg = rng.randint(0, 31)

        prog.append(encode_instr(op, submode=sub, operand=arg, delay=delay))
    return prog


@cocotb.test()
async def test_crv_full_isa_and_coverage(dut):
    """CRV de toda la ISA v0.1 (~4800 ciclos de ejecución) con cobertura funcional del 100 %."""
    rng = Random(CRV_SEED)
    cov = CoverageModel()
    emu = await init_chip(dut)

    for prog_idx in range(16):
        # Reset previo para reiniciar imem_addr=0 antes de cargar cada programa aleatorio
        await step_chip(dut, emu, cov=None, rst_n=0, context=f"isa_p{prog_idx}_rst")
        prog = gen_constrained_isa_program(rng, open_drain_only=False)
        await upload_program_pins(dut, emu, prog, cov=cov)

        wr_stb = 0
        rx_pop = 0
        run_en = 1
        host_nib = 0
        reset_cooldown = 0

        for c in range(420):
            # Inyectar reset síncrono ocasional en mitad de un delay para cubrir ese corner
            if prog_idx < 3 and reset_cooldown == 0 and emu.delay_cnt > 1 and rng.random() < 0.25:
                await step_chip(
                    dut,
                    emu,
                    cov=cov,
                    rst_n=0,
                    ui_in=pack_ui_in(run_en=1),
                    uio_in=rng.randint(0, 255),
                    context=f"isa_p{prog_idx}_mid_rst_{c}",
                )
                reset_cooldown = 40
                # Recargar programa tras el reset síncrono
                await upload_program_pins(dut, emu, prog, cov=cov)
                wr_stb = 0
                rx_pop = 0
                run_en = 1
                continue

            if reset_cooldown > 0:
                reset_cooldown -= 1

            # En la primera fase mantenemos RUN_EN=1 y rx_pop=0 para llenar RX_FIFO (PUSH stall/full);
            # después alternamos RUN_EN y RX_POP para estresar pausas y vaciado.
            if c < 280:
                run_en = 1
                rx_pop = 0
            elif rng.random() < 0.06:
                run_en ^= 1

            if run_en == 1:
                if rng.random() < 0.35:
                    wr_stb ^= 1
                if wr_stb == 0:
                    host_nib = rng.randint(0, 15)
                rx_pop = 0
            else:
                wr_stb = 0
                if rng.random() < 0.45:
                    rx_pop ^= 1

            ui_val = pack_ui_in(wr_stb=wr_stb, run_en=run_en, bist_en=0, rx_pop=rx_pop, host_nib=host_nib)
            uio_val = rng.randint(0, 255)
            await step_chip(
                dut,
                emu,
                cov=cov,
                rst_n=1,
                ui_in=ui_val,
                uio_in=uio_val,
                context=f"isa_p{prog_idx}_c{c}",
            )

    cov.report_and_assert(
        dut._log,
        REQUIRED_ISA_BINS + REQUIRED_DELAY_BINS + ("CORNER:reset_during_delay", "CORNER:pause_during_delay"),
        title="FULL_ISA",
    )


@cocotb.test()
async def test_crv_open_drain_constrained_programs(dut):
    """CRV de programas aleatorios Open-Drain: invariante !(uio_out & uio_oe) en todos los ciclos."""
    rng = Random(CRV_SEED + 1)
    cov = CoverageModel()
    emu = await init_chip(dut)
    saw_active_low_drive = False

    for prog_idx in range(5):
        await step_chip(dut, emu, cov=None, rst_n=0, context=f"od_p{prog_idx}_rst")
        prog = gen_constrained_isa_program(rng, open_drain_only=True)
        await upload_program_pins(dut, emu, prog, cov=cov)

        wr_stb = 0
        host_nib = 0
        for c in range(320):
            if rng.random() < 0.30:
                wr_stb ^= 1
            if wr_stb == 0:
                host_nib = rng.randint(0, 15)
            ui_val = pack_ui_in(wr_stb=wr_stb, run_en=1, bist_en=0, rx_pop=0, host_nib=host_nib)
            st = await step_chip(
                dut,
                emu,
                cov=cov,
                rst_n=1,
                ui_in=ui_val,
                uio_in=rng.randint(0, 255),
                context=f"od_p{prog_idx}_c{c}",
            )
            assert (st["uio_out"] & st["uio_oe"]) == 0, f"Violación OD en od_p{prog_idx}_c{c}"
            assert st["uio_out"] == 0, f"uio_out no es 0 en programa OD en od_p{prog_idx}_c{c}"
            if st["uio_oe"] != 0:
                saw_active_low_drive = True

    assert saw_active_low_drive, "Las pruebas OD no llegaron a conducir ningún 0 activo (prueba vacía)"
    dut._log.info(f"[CRV OPEN_DRAIN] 5 programas verificados ({cov.total_cycles} ciclos), 0 violaciones OD")


@cocotb.test()
async def test_crv_host_fifo_stress_and_reprogramming(dut):
    """CRV de esquinas host/FIFO: nib_cnt abortado, wrap IMEM (>32 palabras), overflow/underflow y push+pull."""
    rng = Random(CRV_SEED + 2)
    cov = CoverageModel()
    emu = await init_chip(dut)

    # Programa productor/consumidor intensivo de 8 palabras (32 % 8 == 0 conserva 0..7 tras wrap)
    fifo_stress_prog = [
        encode_instr(Opcode.WAIT, WaitPol.HIGH, operand=0, delay=0),      # 0: pausa inicial en uio[0]==0
        encode_instr(Opcode.PULL, FifoMode.NOBLOCK, operand=0, delay=0),  # 1
        encode_instr(Opcode.IN, InMode.SHIFT_L, operand=0, delay=0),      # 2
        encode_instr(Opcode.PUSH, FifoMode.NOBLOCK, operand=0, delay=0),  # 3
        encode_instr(Opcode.PULL, FifoMode.BLOCK, operand=0, delay=0),    # 4
        encode_instr(Opcode.PUSH, FifoMode.BLOCK, operand=0, delay=0),    # 5
        encode_instr(Opcode.JMP, JmpCond.ALWAYS, operand=0, delay=0),     # 6
        encode_instr(Opcode.JMP, JmpCond.ALWAYS, operand=0, delay=0),     # 7
    ]

    # Cargar 36 palabras seguidas (>32) para cubrir explícitamente wrap de imem_addr (31 -> 0)
    extended_prog = [fifo_stress_prog[i % len(fifo_stress_prog)] for i in range(36)]
    await upload_program_pins(dut, emu, extended_prog, cov=cov)
    assert emu.imem_addr == 4, f"Se esperaba imem_addr==4 tras 36 palabras, obtenido {emu.imem_addr}"

    # Fase A (80 ciclos): uio_in=0x00 congela en WAIT HIGH 0 mientras host llena TX_FIFO e intenta overflow
    for c in range(80):
        wr_stb = 1 if (c % 2 == 0) else 0
        host_nib = rng.randint(0, 15)
        await step_chip(
            dut,
            emu,
            cov=cov,
            rst_n=1,
            ui_in=pack_ui_in(wr_stb=wr_stb, run_en=1, host_nib=host_nib),
            uio_in=0x00,
            context=f"host_tx_full_c{c}",
        )

    # Fase B (220 ciclos): uio_in=0xFF libera el bucle PULL/PUSH mientras host empuja nibbles TX continuos
    wr_stb = 0
    host_nib = 0
    for c in range(220):
        wr_stb ^= 1
        if wr_stb == 1:
            host_nib = rng.randint(0, 15)
        await step_chip(
            dut,
            emu,
            cov=cov,
            rst_n=1,
            ui_in=pack_ui_in(wr_stb=wr_stb, run_en=1, host_nib=host_nib),
            uio_in=0xFF,
            context=f"host_tx_simul_c{c}",
        )

    # Fase C (600 ciclos): estrés totalmente aleatorio de RUN_EN, WR_STB, RX_POP y nibbles abortados
    wr_stb = 0
    rx_pop = 0
    run_en = 0
    host_nib = 0
    for c in range(600):
        if rng.random() < 0.14:
            run_en ^= 1
        if rng.random() < 0.45:
            wr_stb ^= 1
        if wr_stb == 0:
            host_nib = rng.randint(0, 15)
        if rng.random() < 0.40:
            rx_pop ^= 1

        ui_val = pack_ui_in(wr_stb=wr_stb, run_en=run_en, bist_en=0, rx_pop=rx_pop, host_nib=host_nib)
        await step_chip(
            dut,
            emu,
            cov=cov,
            rst_n=1,
            ui_in=ui_val,
            uio_in=rng.randint(0, 255),
            context=f"host_stress_c{c}",
        )

    cov.report_and_assert(
        dut._log,
        (
            "CORNER:tx_fifo_full",
            "CORNER:rx_fifo_full",
            "CORNER:tx_push_while_full",
            "CORNER:rx_pop_while_empty",
            "CORNER:tx_simul_push_pop",
            "CORNER:nib_cnt_aborted_by_run_en",
            "CORNER:imem_addr_wrap",
        ),
        title="HOST_FIFO_CORNERS",
    )


@cocotb.test()
async def test_crv_bist_and_reset_corners(dut):
    """CRV de BIST_EN con ruido aleatorio en ui_in/uio_in y resets síncronos intercalados."""
    rng = Random(CRV_SEED + 3)
    cov = CoverageModel()
    emu = await init_chip(dut)

    # Cargar una palabra testigo en IMEM[0] y comprobar que BIST nunca la corrompe
    sentinel = encode_instr(Opcode.SET, SetDest.PINS, operand=0x15, delay=0)
    await upload_program_pins(dut, emu, [sentinel], cov=cov)

    bist_en = 1
    for c in range(600):
        rst_n = 0 if c in (180, 390) else 1
        if c in (181, 391):
            await upload_program_pins(dut, emu, [sentinel], cov=cov)
            bist_en = 1
        elif rng.random() < 0.08:
            bist_en ^= 1

        ui_val = pack_ui_in(
            wr_stb=rng.randint(0, 1),
            run_en=rng.randint(0, 1),
            bist_en=bist_en,
            rx_pop=rng.randint(0, 1),
            host_nib=rng.randint(0, 15),
        )
        await step_chip(
            dut,
            emu,
            cov=cov,
            rst_n=rst_n,
            ui_in=ui_val,
            uio_in=rng.randint(0, 255),
            context=f"bist_rand_c{c}",
        )
        if rst_n == 1:
            assert int(dut.user_project.imem[0].value) == sentinel, "BIST corrompió IMEM[0]"
