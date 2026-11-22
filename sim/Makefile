# Icarus Verilog unit tests. `make linktest` (add ARGS=+vcd for a waveform in build/).
IVERILOG ?= iverilog
VVP      ?= vvp
RTL      := ../rtl
ARGS     ?=

.PHONY: all linktest clean
all: linktest

build:
	mkdir -p build

LINKTEST_SRC := tb_linktest.v sys_pll_sim.v $(RTL)/linktest.v $(RTL)/uart_rx.v \
                $(RTL)/uart_tx.v $(RTL)/fifo_sync.v

build/linktest.vvp: $(LINKTEST_SRC) | build
	$(IVERILOG) -g2005 -Wall -Wno-timescale -s tb_linktest -o $@ $(LINKTEST_SRC)

linktest: build/linktest.vvp
	$(VVP) -n $< $(ARGS)

clean:
	rm -rf build
