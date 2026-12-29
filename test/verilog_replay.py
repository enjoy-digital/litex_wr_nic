#
# This file is part of LiteX-WR-NIC.
#
# Copyright (c) 2026 Enjoy-Digital <enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

"""Replay a Migen simulation on the generated Verilog (Verilator): the two can differ, e.g. on slices of
a Cat used as targets."""

import shutil
import subprocess

import pytest

from migen import *
from migen.sim import passive, run_simulation

from litex.gen.fhdl import verilog

_TESTBENCH = """
`timescale 1ns/1ps
module tb(input clk);
    reg  [{ni}-1:0] in_values [0:{n}-1], in_value;
    reg  [{no}-1:0] out_values[0:{n}-1], out_masks[0:{n}-1];
    wire [{no}-1:0] out_value;
    dut dut(.sys_clk(clk), .sys_rst(1'b0), {ports});
    integer k = 0, errors = 0;
    initial begin
        $readmemh("in.hex", in_values);
        $readmemh("out.hex", out_values);
        $readmemh("mask.hex", out_masks);
        in_value = in_values[0];
    end
    always @(posedge clk) begin
        if ((out_value & out_masks[k]) !== out_values[k]) begin
            errors = errors + 1;
            if (errors < 5) $display("cycle %0d: %h instead of %h", k, out_value & out_masks[k], out_values[k]);
        end
        k = k + 1;
        if (k == {n}) begin
            $display("errors %0d", errors);
            $finish;
        end else
            in_value <= in_values[k];
    end
endmodule
"""

_MAIN = """
#include "Vtb.h"
#include "verilated.h"
double sc_time_stamp() { return 0; }
int main() {
    Vtb tb;
    tb.clk = 0;
    while (!Verilated::gotFinish()) {
        tb.eval();
        tb.clk = !tb.clk;
    }
    return 0;
}
"""

def endpoint_inputs(endpoint):
    """Inputs of a module: its sink, driven by the test."""
    return [signal for signal in endpoint.flatten() if signal is not endpoint.ready]

def endpoint_outputs(endpoint):
    """Outputs of a module: its source, whose words are only compared when valid."""
    return [(None, endpoint.valid)] + [(endpoint.valid, signal) for signal in endpoint.flatten()
        if signal is not endpoint.ready and signal is not endpoint.valid]

def replay_on_verilog(tmp_path, new_dut, new_generators):
    """Simulate a module in Migen (one clock, sys), then its Verilog with the same inputs, and compare the
    outputs in each cycle.

    new_dut() returns the module, its inputs and its outputs: (condition or None, signal);
    new_generators(module) returns the generators of the Migen simulation."""
    if shutil.which("verilator") is None:
        pytest.skip("Verilator is required to simulate the generated Verilog")
    dut, inputs, outputs = new_dut()
    ins, outs, masks = [], [], []

    def pack(values, signals):
        value = 0
        for v, signal in zip(reversed(values), reversed(signals)):
            value = (value << len(signal)) | v
        return value

    @passive
    def monitor():
        signals = [signal for _, signal in outputs]
        while True:
            values, enables = [], []
            for signal in inputs:
                values.append((yield signal))
            ins.append(pack(values, inputs))
            values = []
            for condition, signal in outputs:
                enable = 1 if condition is None else (yield condition)
                enables.append((2**len(signal) - 1)*enable)
                values.append(((yield signal) & enables[-1]))
            outs.append(pack(values, signals))
            masks.append(pack(enables, signals))
            yield
    run_simulation(dut, [*new_generators(dut), monitor()])

    dut, inputs, outputs = new_dut()
    outputs = [signal for _, signal in outputs]
    ports   = []
    for prefix, bus, signals in (("i", "in_value", inputs), ("o", "out_value", outputs)):
        offset = 0
        for n, signal in enumerate(signals):
            signal.name_override = f"{prefix}{n}"
            ports.append(f".{prefix}{n}({bus}[{offset} +: {len(signal)}])")
            offset += len(signal)
    dut.clock_domains.cd_sys = ClockDomain("sys")
    verilog.convert(dut, {dut.cd_sys.clk, dut.cd_sys.rst, *inputs, *outputs}, name="dut").write(str(tmp_path / "dut.v"))
    for name, values in (("in", ins), ("out", outs), ("mask", masks)):
        (tmp_path / f"{name}.hex").write_text("\n".join(f"{value:x}" for value in values))
    (tmp_path / "tb.v").write_text(_TESTBENCH.format(n=len(ins), ports=", ".join(ports),
        ni=sum(len(s) for s in inputs), no=sum(len(s) for s in outputs)))
    (tmp_path / "main.cpp").write_text(_MAIN)
    subprocess.run(["verilator", "--cc", "--exe", "--build", "-Wno-fatal", "-Wno-lint", "-Wno-style", "--top-module", "tb",
        "tb.v", "dut.v", "main.cpp"], cwd=tmp_path, check=True, stdout=subprocess.DEVNULL)
    out = subprocess.run(["./obj_dir/Vtb"], cwd=tmp_path, check=True, capture_output=True, text=True, timeout=100).stdout
    assert "errors 0\n" in out, out
    return len(ins)
