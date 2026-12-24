"""Finite dual-clock sequences for the Area 7 reset bridge prototype."""

import cocotb
from cocotb.triggers import ReadOnly, Timer

# ASSUMPTION: simulation-only half periods in ns, with 1 ns drive resolution.
HALF = {"a": 5, "b": 7}
# ASSUMPTION: 35 ns covers three slow rising edges after initialization, five stress rounds.
WINDOW = 35
ROUNDS = 5


class Bench:
    """Check both domains after every step, including periods without edges."""

    def __init__(self, dut):
        self.dut = dut
        self.elapsed = dict.fromkeys(HALF, 0)
        self.healthy = dict.fromkeys(HALF, 0)
        self.count = dict.fromkeys(HALF, None)
        dut.clk_a.value = dut.clk_b.value = 0

    async def run(self, duration, por=1, lock=1, clocks="ab"):
        self.dut.por_n.value = por
        self.dut.pll_locked.value = lock
        if not (por and lock):
            self.healthy.update(dict.fromkeys(HALF, 0))

        for _ in range(duration):
            # Drive edges on whole ns boundaries, sample after NBA updates.
            await Timer(999, "ps")  # # ASSUMPTION: reserve 1 ps for writes
            for d in clocks:
                self.elapsed[d] += 1
                half = HALF[d]
                if self.elapsed[d] % half:
                    continue
                rising = (self.elapsed[d] // half) % 2
                getattr(self.dut, f"clk_{d}").value = rising
                if rising:
                    # Consumer samples the previous output, before release.
                    if self.healthy[d] >= 2:
                        self.count[d] += 1
                    else:
                        self.count[d] = 0
                    if por and lock:
                        self.healthy[d] += 1

            await ReadOnly()
            for d in HALF:
                expected = int(self.healthy[d] >= 2)
                assert int(getattr(self.dut, f"rst_n_{d}").value) == expected, d
                # A synchronous counter is undefined until its first reset edge.
                if self.count[d] is not None:
                    assert int(getattr(self.dut, f"cnt_{d}").value) == self.count[d], d
            # ASSUMPTION: move into a writable phase between clock transitions.
            await Timer(1, "ps")


async def initialize(dut):
    bench = Bench(dut)
    # ASSUMPTION: hold reset for 14 ticks so both consumers see reset.
    await bench.run(14, por=0, lock=0)
    return bench


@cocotb.test()
async def exact_release(dut):
    bench = await initialize(dut)
    await bench.run(WINDOW)
    assert bench.count["a"] > bench.count["b"] > 0


@cocotb.test()
async def por_without_edges(dut):
    bench = await initialize(dut)
    await bench.run(WINDOW)
    await bench.run(WINDOW, por=0, clocks="")
    await bench.run(WINDOW, por=0)
    await bench.run(WINDOW)


@cocotb.test()
async def lock_loss_while_running(dut):
    bench = await initialize(dut)
    await bench.run(WINDOW)
    await bench.run(WINDOW, lock=0)
    await bench.run(WINDOW)


@cocotb.test()
async def interrupted_release(dut):
    bench = await initialize(dut)
    # ASSUMPTION: ticks 15 and 21 are the first A and B edges.
    # Pulse lock low entirely between rising edges to clear partial progress.
    await bench.run(8)
    assert bench.healthy == {"a": 1, "b": 1}
    await bench.run(1, lock=0)
    await bench.run(WINDOW)


@cocotb.test()
async def repeated_resets(dut):
    bench = await initialize(dut)
    await bench.run(WINDOW)
    for i in range(ROUNDS):
        await bench.run(WINDOW, por=i % 2, lock=1 - i % 2)
        await bench.run(WINDOW)


@cocotb.test()
async def stopped_clock_recovery(dut):
    bench = await initialize(dut)
    await bench.run(WINDOW)
    assert bench.count["b"] > 0
    await bench.run(WINDOW, por=0, clocks="a")
    await bench.run(WINDOW, clocks="a")
    assert bench.count["a"] > 0 and bench.healthy["b"] == 0
    # B paused just after a rising edge. Allow three full periods.
    await bench.run(3 * 2 * HALF["b"])
    assert bench.count["b"] == 1
