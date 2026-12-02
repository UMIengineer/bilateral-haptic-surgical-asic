`timescale 1ns / 1ps

module haptic_control_core #(
    parameter logic [8:0] PWM_PERIOD = 9'd500  // 50 MHz clk / 500 = 100 kHz PWM
)(
    input  logic        clk,                 // 50 MHz system clock
    input  logic        rst_n,               // Active-low synchronous reset

    // Sensor & Feedback Inputs (12-bit unsigned ADC codes)
    input  logic        sample_valid,        // Single-cycle strobe when new ADC sample arrives
    input  logic [11:0] tip_force_in,        // Distal instrument force sensor
    input  logic [11:0] i_sense_in,          // Inline 50 mOhm shunt current sense

    // Host Control & Configuration Registers
    input  logic        host_heartbeat,      // Must toggle periodically from host controller
    input  logic        safe_clear,          // Clears latched fault once fault condition clears
    input  logic [3:0]  gain_sel,            // Force amplification factor (1x..15x)
    input  logic [7:0]  damp_coeff,          // Passivity damping coefficient
    input  logic [7:0]  kp,                  // PI proportional gain (Q4.4)
    input  logic [7:0]  ki,                  // PI integral gain (Q2.6)
    input  logic [11:0] max_force_thresh,    // Over-force safety threshold
    input  logic [11:0] max_current_limit,   // Maximum allowed coil current
    input  logic [15:0] wdt_timeout_cycles,  // Host heartbeat timeout limit
    input  logic [5:0]  deadtime_cycles,     // Non-overlapping PWM dead-time

    // Power Stage & Safety Outputs
    output logic        pwm_h,               // High-side gate pre-driver PWM
    output logic        pwm_l,               // Low-side gate pre-driver PWM
    output logic        fault_cutoff_n,      // Active-low hardware gate enable cutoff
    output logic [2:0]  fault_code,          // [2]=ADC fault, [1]=WDT timeout, [0]=Over-force
    output logic [11:0] i_ref_mon            // Debug monitor for target current
);

    // -------------------------------------------------------------------------
    // 1. Haptic Force Amplification & Passivity Damping DSP
    // -------------------------------------------------------------------------
    logic [11:0]        prev_force;
    logic signed [12:0] delta_force;
    logic signed [17:0] scaled_force;
    logic signed [21:0] damp_prod;
    logic signed [20:0] damp_term;
    logic signed [21:0] raw_i_ref;
    logic [11:0]        i_ref;

    always_comb begin
        delta_force  = 13'($signed({1'b0, tip_force_in})) - 13'($signed({1'b0, prev_force}));
        scaled_force = 18'($signed({6'd0, tip_force_in})) * 18'($signed({14'd0, gain_sel}));
        damp_prod    = 22'(delta_force) * 22'($signed({14'd0, damp_coeff}));
        damp_term    = 21'(damp_prod >>> 3);
        raw_i_ref    = 22'(scaled_force) - 22'(damp_term);
    end

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            prev_force <= 12'd0;
            i_ref      <= 12'd0;
        end else if (sample_valid) begin
            prev_force <= tip_force_in;

            // Clamp negative raw_i_ref to 0 and cap at max_current_limit
            if (raw_i_ref <= 22'sd0) begin
                i_ref <= 12'd0;
            end else if (raw_i_ref > $signed({10'd0, max_current_limit})) begin
                i_ref <= max_current_limit;
            end else begin
                i_ref <= raw_i_ref[11:0];
            end
        end
    end

    assign i_ref_mon = i_ref;

    // -------------------------------------------------------------------------
    // 2. Hardware Safety Watchdog & Glitch-Filtered Interlock
    // -------------------------------------------------------------------------
    logic [1:0]  overforce_cnt;
    logic [2:0]  adc_fault_cnt;
    logic        hb_prev;
    logic [15:0] wdt_cnt;
    logic        fault_latched;
    logic [2:0]  active_faults;

    always_comb begin
        active_faults[0] = (overforce_cnt >= 2'd3);
        active_faults[1] = (wdt_cnt >= wdt_timeout_cycles);
        active_faults[2] = (adc_fault_cnt >= 3'd4);
    end

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            overforce_cnt <= 2'd0;
            adc_fault_cnt <= 3'd0;
            hb_prev       <= 1'b0;
            wdt_cnt       <= 16'd0;
            fault_latched <= 1'b0;
            fault_code    <= 3'b000;
        end else begin
            // Host heartbeat edge monitor
            hb_prev <= host_heartbeat;
            if (host_heartbeat != hb_prev) begin
                wdt_cnt <= 16'd0;
            end else if (wdt_cnt < wdt_timeout_cycles) begin
                wdt_cnt <= wdt_cnt + 16'd1;
            end

            // Sample-based force & ADC range fault counters
            if (sample_valid) begin
                if (tip_force_in > max_force_thresh) begin
                    if (overforce_cnt < 2'd3)
                        overforce_cnt <= overforce_cnt + 2'd1;
                end else begin
                    overforce_cnt <= 2'd0;
                end

                // Detect open-wire (0xFFF) or shorted-sensor (0x000) fault
                if (tip_force_in == 12'h000 || tip_force_in == 12'hFFF) begin
                    if (adc_fault_cnt < 3'd4)
                        adc_fault_cnt <= adc_fault_cnt + 3'd1;
                end else begin
                    adc_fault_cnt <= 3'd0;
                end
            end

            // Latch any triggered fault immediately
            if (|active_faults) begin
                fault_latched <= 1'b1;
                fault_code    <= fault_code | active_faults;
            end else if (safe_clear) begin
                fault_latched <= 1'b0;
                fault_code    <= 3'b000;
            end
        end
    end

    assign fault_cutoff_n = ~fault_latched;

    // -------------------------------------------------------------------------
    // 3. Closed-Loop Digital PI Current Controller (100 kHz Frame Rate)
    // -------------------------------------------------------------------------
    logic [8:0]         pwm_cnt;
    logic [8:0]         duty_reg;
    logic signed [12:0] curr_err;
    logic signed [21:0] p_prod;
    logic signed [21:0] p_term;
    logic signed [21:0] i_prod;
    logic signed [23:0] integ_acc;
    logic signed [23:0] integ_next;
    logic signed [23:0] pi_total;

    always_comb begin
        curr_err   = 13'($signed({1'b0, i_ref})) - 13'($signed({1'b0, i_sense_in}));
        p_prod     = 22'(curr_err) * 22'($signed({14'd0, kp}));
        p_term     = p_prod >>> 4;
        i_prod     = 22'(curr_err) * 22'($signed({14'd0, ki}));
        integ_next = integ_acc + 24'(i_prod >>> 6);
        pi_total   = 24'(p_term) + (integ_acc >>> 6);
    end

    always_ff @(posedge clk) begin
        if (!rst_n || fault_latched) begin
            pwm_cnt   <= 9'd0;
            duty_reg  <= 9'd0;
            integ_acc <= 24'sd0;
        end else begin
            if (pwm_cnt == PWM_PERIOD - 9'd1) begin
                pwm_cnt <= 9'd0;

                // Anti-windup clamping on integral accumulator
                if (integ_next < 24'sd0) begin
                    integ_acc <= 24'sd0;
                end else if (integ_next > 24'sd31000) begin
                    integ_acc <= 24'sd31000;
                end else begin
                    integ_acc <= integ_next;
                end

                // Clamp duty cycle to [0, PWM_PERIOD - 1]
                if (pi_total <= 24'sd0) begin
                    duty_reg <= 9'd0;
                end else if (pi_total >= $signed({15'd0, PWM_PERIOD})) begin
                    duty_reg <= PWM_PERIOD - 9'd1;
                end else begin
                    duty_reg <= pi_total[8:0];
                end
            end else begin
                pwm_cnt <= pwm_cnt + 9'd1;
            end
        end
    end

    // -------------------------------------------------------------------------
    // 4. Complementary PWM Generator with Non-Overlapping Dead-Time
    // -------------------------------------------------------------------------
    logic [8:0] dt_ext;
    assign dt_ext = {3'd0, deadtime_cycles};

    always_ff @(posedge clk) begin
        if (!rst_n || fault_latched || (duty_reg == 9'd0)) begin
            pwm_h <= 1'b0;
            pwm_l <= 1'b0;
        end else begin
            // High-side active window: [deadtime, duty_reg - 1]
            pwm_h <= (pwm_cnt >= dt_ext) && (pwm_cnt < duty_reg);
            // Low-side active window: [duty_reg + deadtime, PWM_PERIOD - 1]
            pwm_l <= (pwm_cnt >= (duty_reg + dt_ext)) && (pwm_cnt < PWM_PERIOD);
        end
    end

endmodule
