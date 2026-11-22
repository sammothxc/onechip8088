# Icarus Verilog testbenches: `make linktest`, `make probe` (ARGS=+vcd for a waveform in build/).
IVERILOG ?= iverilog
VVP      ?= vvp
RTL      := ../rtl
ARGS     ?=

.PHONY: all linktest probe clean
all: linktest probe

build:
	mkdir -p build

LINKTEST_SRC := tb_linktest.v sys_pll_sim.v $(RTL)/linktest.v $(RTL)/uart_rx.v \
                $(RTL)/uart_tx.v $(RTL)/fifo_sync.v

build/linktest.vvp: $(LINKTEST_SRC) | build
	$(IVERILOG) -g2005 -Wall -Wno-timescale -s tb_linktest -o $@ $(LINKTEST_SRC)

linktest: build/linktest.vvp
	$(VVP) -n $< $(ARGS)

PROBE_SRC := tb_probe.v sys_pll_sim.v sdram_model.v $(RTL)/probe.v $(RTL)/uart_rx.v \
             $(RTL)/uart_tx.v $(RTL)/crc16.v $(RTL)/link_rx.v $(RTL)/link_tx.v \
             $(RTL)/bridge.v $(RTL)/sdram.v $(RTL)/video/timing.v $(RTL)/video/vram.v \
             $(RTL)/video/cga_text.v $(RTL)/spi_master.v $(RTL)/ps2_rx.v
# init files are relative to the Quartus project dir by default; point them at rtl/ from here
VIDEO_DEFS := -DSIM -DVRAM_LO_HEX='"../rtl/video/vram_lo.hex"' -DVRAM_HI_HEX='"../rtl/video/vram_hi.hex"' \
              -DFONT_HEX='"../rtl/video/font_cp437.hex"'

build/probe.vvp: $(PROBE_SRC) | build
	$(IVERILOG) -g2005 -Wall -Wno-timescale $(VIDEO_DEFS) -s tb_probe -o $@ $(PROBE_SRC)

probe: build/probe.vvp
	$(VVP) -n $< $(ARGS)

clean:
	rm -rf build
