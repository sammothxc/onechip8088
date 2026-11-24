# Icarus Verilog testbenches: `make linktest`, `make probe` (ARGS=+vcd for a waveform in build/).
IVERILOG ?= iverilog
VVP      ?= vvp
RTL      := ../rtl
ARGS     ?=

.PHONY: all linktest probe cpu_smoke sst xt vxt vsoc clean
all: linktest probe cpu_smoke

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
             $(RTL)/video/cga_text_vram.v $(RTL)/spi_master.v $(RTL)/ps2_rx.v
# init files are relative to the Quartus project dir by default; point them at rtl/ from here
VIDEO_DEFS := -DSIM -DBOOTROM_HEX='"../rtl/bootrom/sdboot.hex"' -DVRAM_LO_HEX='"../rtl/video/vram_lo.hex"' -DVRAM_HI_HEX='"../rtl/video/vram_hi.hex"' \
              -DFONT_HEX='"../rtl/video/font_cp437.hex"'

build/probe.vvp: $(PROBE_SRC) | build
	$(IVERILOG) -g2005 -Wall -Wno-timescale $(VIDEO_DEFS) -s tb_probe -o $@ $(PROBE_SRC)

probe: build/probe.vvp
	$(VVP) -n $< $(ARGS)

# CPU=mcl86 (default, 8088) or CPU=next186 (80186; tools/fetch_next186.sh fetches the core).
# The SoC simulator for each lives in its own directory (build/vsoc, build/vsoc186).
CPU ?= mcl86
ifeq ($(CPU),next186)
CPU_SRC  := $(RTL)/cpu/next186_cpu.v $(RTL)/ext/next186/Next186_CPU.v \
            $(RTL)/ext/next186/Next186_ALU.v $(RTL)/ext/next186/Next186_Regs.v
CPU_DEFS := -DCPU_NEXT186
SOCDIR   := vsoc186
else
CPU_SRC  := $(RTL)/cpu/cpu86.v $(RTL)/cpu/biu_sync.v $(RTL)/mcl86/eu.v $(RTL)/mcl86/eu_rom.v
CPU_DEFS := -DMCL86_UCODE_HEX='"../rtl/mcl86/ucode_oc.hex"'
SOCDIR   := vsoc
endif

build/cpu_smoke.vvp: cpu/tb_cpu_smoke.v $(CPU_SRC) cpu/smoke.hex | build
	$(IVERILOG) -g2005 -Wall -Wno-timescale -Wno-implicit $(CPU_DEFS) -s tb_cpu_smoke -o $@ cpu/tb_cpu_smoke.v $(CPU_SRC)

cpu_smoke: build/cpu_smoke.vvp
	$(VVP) -n $< $(ARGS)

# SingleStepTests 8088: SST_ARGS are passed to tools/sst.py (e.g. -n 25 --only 00,8B)
SST_ARGS ?= -n 25
build/sst.vvp: cpu/tb_sst.v $(CPU_SRC) | build
	$(IVERILOG) -g2005 -Wall -Wno-timescale -Wno-implicit $(CPU_DEFS) -s tb_sst -o $@ cpu/tb_sst.v $(CPU_SRC)

sst: build/sst.vvp
	cd .. && python3 tools/sst.py gen $(SST_ARGS) -o sim/build/sst.vec
	$(VVP) -n $< $(ARGS)

# Whole PC/XT (CPU + chipset) running the BIOS from fw/build/bios.bin (fw/build_bios.sh)
XT_SRC := sys/tb_xt.v $(RTL)/chipset/xt_core.v $(RTL)/chipset/pic8259.v $(RTL)/chipset/pit8253.v \
          $(RTL)/chipset/ppi_xt.v $(RTL)/chipset/uart8250.v $(RTL)/chipset/linkdisk.v $(CPU_SRC)
ELKS_IMG ?= $(HOME)/.cache/onechip8088/elks/v0.9.2/hd32mbr-minix.img
XT_ARGS ?=
build/bios.hex: ../fw/build/bios.bin | build
	python3 -c "import sys; d=open(sys.argv[1],'rb').read(); open(sys.argv[2],'w').write('\\n'.join('%02x'%b for b in d)+'\\n')" $< $@

build/linkdisk.hex: ../fw/linkdisk.asm ../tools/romsum.py | build
	nasm -f bin -o ../fw/build/linkdisk.bin ../fw/linkdisk.asm && python3 ../tools/romsum.py ../fw/build/linkdisk.bin
	python3 -c "import sys; d=open(sys.argv[1],'rb').read(); open(sys.argv[2],'w').write('\\n'.join('%02x'%b for b in d)+'\\n')" ../fw/build/linkdisk.bin $@

build/disk.img: | build
	ln -sf $(ELKS_IMG) $@

build/xt.vvp: $(XT_SRC) | build
	$(IVERILOG) -g2005 -Wall -Wno-timescale -Wno-implicit $(CPU_DEFS) -s tb_xt -o $@ $(XT_SRC)

xt: build/xt.vvp build/bios.hex build/linkdisk.hex build/disk.img
	$(VVP) -n $< $(XT_ARGS)

# The same system testbench under Verilator (~100x faster): make vxt XT_ARGS=+ms=3000
VERILATOR ?= verilator
VFLAGS := --binary --timing -j 8 -O3 -CFLAGS -O2 -Wno-fatal -Wno-lint -Wno-style -Wno-MULTIDRIVEN \
          -Wno-TIMESCALEMOD -Wno-UNOPTFLAT
build/vxt/vxt: $(XT_SRC) | build
	$(VERILATOR) $(VFLAGS) --top-module tb_xt $(CPU_DEFS) --Mdir build/vxt -o vxt $(XT_SRC) > build/vxt.log 2>&1 || (tail -20 build/vxt.log; false)

vxt: build/vxt/vxt build/bios.hex build/linkdisk.hex build/disk.img
	./build/vxt/vxt $(XT_ARGS)

# Whole SoC (rtl/soc.v) with the SDRAM model, playing the host over the link (Verilator)
SOC_SRC := sys/tb_soc.v sys_pll_sim.v sdram_model.v sdcard_model.v $(RTL)/soc.v $(RTL)/uart_rx.v $(RTL)/uart_tx.v \
           $(RTL)/crc16.v $(RTL)/link_rx.v $(RTL)/link_tx.v $(RTL)/bridge.v $(RTL)/sdram.v $(RTL)/cache.v $(RTL)/sd_dma.v \
           $(RTL)/spi_master.v $(RTL)/ps2_rx.v $(RTL)/kbd_xlat.v $(RTL)/video/timing.v \
           $(RTL)/video/cga_text.v $(RTL)/net/ne2k.v $(RTL)/chipset/xt_core.v \
           $(RTL)/chipset/pic8259.v $(RTL)/chipset/pit8253.v $(RTL)/chipset/ppi_xt.v \
           $(RTL)/chipset/uart8250.v $(RTL)/chipset/linkdisk.v $(CPU_SRC)
build/$(SOCDIR)/vsoc: $(SOC_SRC) | build
	$(VERILATOR) $(VFLAGS) --top-module tb_soc $(CPU_DEFS) $(VIDEO_DEFS) --Mdir build/$(SOCDIR) -o vsoc $(SOC_SRC) > build/$(SOCDIR).log 2>&1 || (grep -E "%Error" build/$(SOCDIR).log | head -20; false)

build/sdcard.img: ../fw/build/sdrom.bin ../fw/build/bios.bin ../tools/mksd.py
	python3 ../tools/mksd.py $(ELKS_IMG) -o $@

vsoc: build/$(SOCDIR)/vsoc build/bios.hex build/linkdisk.hex build/disk.img build/sdcard.img
	./build/$(SOCDIR)/vsoc $(XT_ARGS)

clean:
	rm -rf build
