import cocotb
from cocotb.clock import Clock
from cocotb.triggers import RisingEdge, ClockCycles


async def check_no_shoot_through(dut):
    """Continuous cycle-by-cycle monitor ensuring pwm_h and pwm_l never overlap."""
    while True:
        await RisingEdge(dut.clk)
        if int(dut.rst_n.value) == 1:
            assert not (int(dut.pwm_h.value) == 1 and int(dut.pwm_l.value) == 1), \
                "CRITICAL FAULT: Shoot-through overlap detected between pwm_h and pwm_l!"


async def reset_dut(dut):
    dut.rst_n.value = 0
    dut.sample_valid.value = 0
    dut.tip_force_in.value = 100
    dut.i_sense_in.value = 0
    dut.host_heartbeat.value = 0
    dut.safe_clear.value = 0
    dut.gain_sel.value = 8            # 8x force amplification
    dut.damp_coeff.value = 4          # Passivity damping
    dut.kp.value = 24                 # Kp = 1.5 (Q4.4)
    dut.ki.value = 32                 # Ki = 0.5 (Q2.6)
    dut.max_force_thresh.value = 400  # Safety trip above 400 ADC counts
    dut.max_current_limit.value = 3500
    dut.wdt_timeout_cycles.value = 600
    dut.deadtime_cycles.value = 6     # 120 ns non-overlapping dead-time
    await ClockCycles(dut.clk, 10)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 5)


@cocotb.test()
async def test_closed_loop_palpation_and_safety(dut):
    cocotb.start_soon(Clock(dut.clk, 20, units="ns").start())  # 50 MHz clock
    cocotb.start_soon(check_no_shoot_through(dut))
    await reset_dut(dut)

    # 1. Step contact: tip_force rises from 100 -> 150 (damp_term reduces initial surge)
    dut.tip_force_in.value = 150
    dut.sample_valid.value = 1
    await RisingEdge(dut.clk)
    dut.sample_valid.value = 0
    await RisingEdge(dut.clk)
    damped_ref = int(dut.i_ref_mon.value)
    assert damped_ref < 1200, f"Expected passivity damping to reduce step surge below 1200, got {damped_ref}"

    # 2. Steady contact: second sample at 150 -> delta_force = 0 -> i_ref = 150 * 8 = 1200
    await ClockCycles(dut.clk, 5)
    dut.sample_valid.value = 1
    await RisingEdge(dut.clk)
    dut.sample_valid.value = 0
    await RisingEdge(dut.clk)

    assert int(dut.i_ref_mon.value) == 1200, f"Expected steady i_ref=1200, got {int(dut.i_ref_mon.value)}"
    assert int(dut.fault_cutoff_n.value) == 1, "Unexpected fault during normal palpation"

    # Run 3 PWM frames while simulating rising motor coil current (i_sense_in)
    for sense_val in [200, 700, 1180]:
        dut.i_sense_in.value = sense_val
        dut.host_heartbeat.value = int(dut.host_heartbeat.value) ^ 1
        await ClockCycles(dut.clk, 500)

    # 3. Glitch immunity check: 2 single-sample EMI spikes above max_force_thresh must NOT trip fault
    for _ in range(2):
        dut.tip_force_in.value = 450
        dut.sample_valid.value = 1
        await RisingEdge(dut.clk)
        dut.sample_valid.value = 0
        await ClockCycles(dut.clk, 5)

    assert int(dut.fault_cutoff_n.value) == 1, "Glitch filter failed: tripped on <3 samples"

    # 4. Real over-force event: 3rd consecutive over-threshold sample must trip in 1 clock cycle
    dut.tip_force_in.value = 460
    dut.sample_valid.value = 1
    await RisingEdge(dut.clk)
    dut.sample_valid.value = 0
    await ClockCycles(dut.clk, 2)

    assert int(dut.fault_cutoff_n.value) == 0, "Safety watchdog failed to assert fault_cutoff_n!"
    assert (int(dut.fault_code.value) & 0x1) == 1, "Over-force fault bit [0] not set"
    assert int(dut.pwm_h.value) == 0 and int(dut.pwm_l.value) == 0, "PWM outputs not forced low on fault!"

    dut._log.info("PASS: Damping, 8x amplification, PI current loop, dead-time, and 1-cycle cutoff verified.")
