SIM ?= verilator
TOPLEVEL_LANG ?= verilog

VERILOG_SOURCES += $(PWD)/../rtl/haptic_control_core.sv
TOPLEVEL = haptic_control_core
MODULE = test_haptic_core

EXTRA_ARGS += --trace --trace-structs -Wall

include $(shell cocotb-config --makefiles)/Makefile.sim
