from pathlib import Path
import sys

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import RisingEdge, Timer

# Añadimos model/ al path para reutilizar la especificación oficial (isa.py)
sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "model"))

from isa import BIST_BYTES, BIST_PROGRAM, MEM_DEPTH, pack_ui_in

async def init_dut(dut, reset_cycles: int = 2):
    """Arranca el reloj de 50 MHz (20 ns) y aplica reset síncrono."""
    clock = Clock(dut.clk, 20, units="ns")
    cocotb.start_soon(clock.start())

    dut.rst_n.value = 0
    dut.ui_sync2.value = 0
    dut.tx_full.value = 0
    dut.rx_empty.value = 1
    dut.bist_pc.value = 0

    for _ in range(reset_cycles):
        await RisingEdge(dut.clk)
        await Timer(1, unit="ns")

    dut.rst_n.value = 1
    await Timer(1, unit="ns")

async def step_cycle(
    dut,
    *,
    wr_stb: int = 0,
    run_en: int = 0,
    bist_en: int = 0,
    rx_pop: int = 0,
    host_nib: int = 0,
    tx_full: int = 0,
    rx_empty: int = 1,
    bist_pc: int = 0,
    rst_n: int = 1,
) -> dict:
    """
    Aplica entradas, captura las salidas combinacionales ANTES del flanco de reloj
    (tal como las verán IMEM y las FIFOs) y avanza 1 ciclo completo.
    """

    dut.rst_n.value = rst_n
    dut.ui_sync2.value = pack_ui_in(
        wr_stb=wr_stb, run_en=run_en, bist_en=bist_en, rx_pop=rx_pop, host_nib=host_nib
    )
    dut.tx_full.value = tx_full
    dut.rx_empty.value = rx_empty
    dut.bist_pc.value = bist_pc

    # 1) Esperamos 1 ns para que se estabilice la lógica combinacional ANTES del posedge
    await Timer(1, unit="ns")
    strobes = {
        "effective_run": int(dut.effective_run.value),
        "imem_we": int(dut.imem_we.value),
        "imem_waddr": int(dut.imem_waddr.value),
        "imem_wdata": int(dut.imem_wdata.value),
        "tx_push": int(dut.tx_push.value),
        "tx_data": int(dut.tx_data.value),
        "rx_pop": int(dut.rx_pop.value),
        "bist_instr": int(dut.bist_instr.value),
    }

    # 2) Flanco de reloj: aquí se actualizan los 24 flip-flops internos de host_interface
    await RisingEdge(dut.clk)
    await Timer(1, unit="ns")
    return strobes

@cocotb.test()
async def test_reset_and_bist_rom(dut):
    """En reset no puede haber strobes activos; la micro-ROM BIST coincide con isa.py."""
    await init_dut(dut)

    # Incluso con entradas activas durante rst_n=0, todos los strobes deben ser 0
    s = await step_cycle(dut, rst_n=0, wr_stb=1, bist_en=1, rx_pop=1, rx_empty=0, host_nib=0xF)
    assert s["imem_we"] == 0 and s["tx_push"] == 0 and s["rx_pop"] == 0

    # Comprobamos las 8 palabras de la micro-ROM BIST contra BIST_PROGRAM de model/isa.py
    for pc, expected_word in enumerate(BIST_PROGRAM):
        dut.bist_pc.value = pc
        await Timer(1, unit="ns")
        got = int(dut.bist_instr.value)
        assert got == expected_word, f"BIST ROM[{pc}] = 0x{got:04X}, esperado 0x{expected_word:04X}"

@cocotb.test()
async def test_imem_nibble_load_and_wrap(dut):
    """Carga 33 instrucciones (4 nibbles MSB-first), valida detección de flanco y wrap 31->0."""
    await init_dut(dut)

    # 33 palabras distintas para comprobar también la vuelta de dirección 31 -> 0
    words = [((0xA000 | (i << 4) | (i & 0xF)) & 0xFFFF) for i in range(MEM_DEPTH + 1)]

    for i, word in enumerate(words):
        nibbles = [(word >> 12) & 0xF, (word >> 8) & 0xF, (word >> 4) & 0xF, word & 0xF]
        for k, nib in enumerate(nibbles):
            # Flanco de subida de WR_STB: solo el 4.º nibble (k == 3) escribe en IMEM
            s = await step_cycle(dut, wr_stb=1, run_en=0, host_nib=nib)
            if k < 3:
                assert s["imem_we"] == 0, f"imem_we prematuro en nibble {k}"
            else:
                assert s["imem_we"] == 1, f"Faltó imem_we en palabra {i}"
                assert s["imem_waddr"] == (i % MEM_DEPTH)
                assert s["imem_wdata"] == word

            # Mantener WR_STB=1 un ciclo extra NO debe volver a capturar el nibble
            s_hold = await step_cycle(dut, wr_stb=1, run_en=0, host_nib=nib)
            assert s_hold["imem_we"] == 0, "WR_STB mantenido disparó una segunda captura"

            # Bajamos WR_STB para preparar el siguiente flanco de subida
            s_low = await step_cycle(dut, wr_stb=0, run_en=0, host_nib=0)
            assert s_low["imem_we"] == 0

@cocotb.test()
async def test_tx_fifo_nibble_push_and_full_guard(dut):
    """Con RUN_EN=1 empuja bytes cada 2 nibbles y respeta tx_full=1 sin desincronizarse."""
    await init_dut(dut)

    async def send_tx_byte(byte_val: int, tx_full: int = 0) -> dict:
        hi, lo = (byte_val >> 4) & 0xF, byte_val & 0xF
        s_hi = await step_cycle(dut, wr_stb=1, run_en=1, host_nib=hi, tx_full=tx_full)
        assert s_hi["tx_push"] == 0
        await step_cycle(dut, wr_stb=0, run_en=1, tx_full=tx_full)
        s_lo = await step_cycle(dut, wr_stb=1, run_en=1, host_nib=lo, tx_full=tx_full)
        await step_cycle(dut, wr_stb=0, run_en=1, tx_full=tx_full)
        return s_lo

    # Envío normal de 2 bytes
    for b in (0xA5, 0x3C):
        s = await send_tx_byte(b, tx_full=0)
        assert s["tx_push"] == 1 and s["tx_data"] == b

    # Con tx_full=1: el push se descarta pero nib_cnt debe volver a 0
    s_blocked = await send_tx_byte(0xDE, tx_full=1)
    assert s_blocked["tx_push"] == 0
    assert int(dut.nib_cnt.value) == 0

    # El siguiente byte con espacio libre debe llegar intacto (sin desfase de nibbles)
    s_ok = await send_tx_byte(0x5A, tx_full=0)
    assert s_ok["tx_push"] == 1 and s_ok["tx_data"] == 0x5A

@cocotb.test()
async def test_run_en_change_aborts_partial_nibble(dut):
    """Cambiar RUN_EN a mitad de un ensamblado resetea nib_cnt sin corromper datos."""
    await init_dut(dut)

    # 1) Metemos 2 nibbles sueltos en modo carga (RUN_EN=0) -> nib_cnt queda en 2
    for nib in (0xF, 0xE):
        await step_cycle(dut, wr_stb=1, run_en=0, host_nib=nib)
        await step_cycle(dut, wr_stb=0, run_en=0)
    assert int(dut.nib_cnt.value) == 2

    # Al subir RUN_EN=1 (incluso sin pulso WR_STB), run_en_changed limpia nib_cnt a 0
    await step_cycle(dut, wr_stb=0, run_en=1)
    assert int(dut.nib_cnt.value) == 0

    # El byte TX 0x7B debe ensamblarse limpio (sin arrastrar 0xE)
    s_hi = await step_cycle(dut, wr_stb=1, run_en=1, host_nib=0x7)
    assert s_hi["tx_push"] == 0
    await step_cycle(dut, wr_stb=0, run_en=1)
    s_lo = await step_cycle(dut, wr_stb=1, run_en=1, host_nib=0xB)
    assert s_lo["tx_push"] == 1 and s_lo["tx_data"] == 0x7B
    await step_cycle(dut, wr_stb=0, run_en=1)

    # 2) Caso inverso: 1 nibble suelto con RUN_EN=1, y en el MISMO ciclo que baja RUN_EN=0
    #    enviamos el primer nibble de la palabra 0x1234 -> debe entrar como nibble 0
    await step_cycle(dut, wr_stb=1, run_en=1, host_nib=0x9)
    await step_cycle(dut, wr_stb=0, run_en=1)
    assert int(dut.nib_cnt.value) == 1

    for k, nib in enumerate((0x1, 0x2, 0x3, 0x4)):
        s = await step_cycle(dut, wr_stb=1, run_en=0, host_nib=nib)
        if k < 3:
            assert s["imem_we"] == 0
        else:
            assert s["imem_we"] == 1
            assert s["imem_waddr"] == 0
            assert s["imem_wdata"] == 0x1234
        await step_cycle(dut, wr_stb=0, run_en=0)

@cocotb.test()
async def test_rx_pop_gating_and_edge(dut):
    """rx_pop solo pulsa 1 ciclo en flanco de subida con RUN_EN=0, BIST_EN=0 y rx_empty=0."""
    await init_dut(dut)

    # Flanco válido: debe pulsar exactamente 1 ciclo
    s1 = await step_cycle(dut, rx_pop=1, run_en=0, bist_en=0, rx_empty=0)
    assert s1["rx_pop"] == 1
    # Mantener RX_POP=1 un ciclo más NO repite el pulso
    s2 = await step_cycle(dut, rx_pop=1, run_en=0, bist_en=0, rx_empty=0)
    assert s2["rx_pop"] == 0
    await step_cycle(dut, rx_pop=0, run_en=0, bist_en=0, rx_empty=0)

    # Casos bloqueados: FIFO vacía, RUN_EN=1 y BIST_EN=1
    for kwargs in (
        {"rx_empty": 1, "run_en": 0, "bist_en": 0},
        {"rx_empty": 0, "run_en": 1, "bist_en": 0},
        {"rx_empty": 0, "run_en": 0, "bist_en": 1},
    ):
        s_blk = await step_cycle(dut, rx_pop=1, **kwargs)
        assert s_blk["rx_pop"] == 0, f"rx_pop debería quedar bloqueado con {kwargs}"
        await step_cycle(dut, rx_pop=0, **kwargs)


@cocotb.test()
async def test_bist_feeder_and_priority(dut):
    """BIST empuja 'O', 'K', '\\n' respetando tx_full, para en 3 e ignora WR_STB/RX_POP."""
    await init_dut(dut)

    # Byte 0 ('O')
    s0 = await step_cycle(dut, bist_en=1, tx_full=0)
    assert s0["effective_run"] == 1
    assert s0["tx_push"] == 1 and s0["tx_data"] == BIST_BYTES[0]

    # Backpressure con tx_full=1: no empuja ni avanza bist_idx
    s_wait = await step_cycle(dut, bist_en=1, tx_full=1)
    assert s_wait["tx_push"] == 0
    assert int(dut.bist_idx.value) == 1

    # Byte 1 ('K') con WR_STB y RX_POP activos a la vez: BIST tiene prioridad total
    s1 = await step_cycle(dut, bist_en=1, tx_full=0, wr_stb=1, rx_pop=1, rx_empty=0, host_nib=0xF)
    assert s1["tx_push"] == 1 and s1["tx_data"] == BIST_BYTES[1]
    assert s1["imem_we"] == 0 and s1["rx_pop"] == 0

    # Byte 2 ('\n')
    s2 = await step_cycle(dut, bist_en=1, tx_full=0)
    assert s2["tx_push"] == 1 and s2["tx_data"] == BIST_BYTES[2]

    # Tras los 3 bytes se detiene indefinidamente hasta el siguiente reset
    for _ in range(3):
        s_done = await step_cycle(dut, bist_en=1, tx_full=0)
        assert s_done["tx_push"] == 0