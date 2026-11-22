# onechip8088 firmware: make -C fw
#   build/bios.bin       system BIOS (fetched and built by build_bios.sh; GPL-3, not vendored)
#   build/linkdisk.bin   INT 13h over the host link (ocb.py boot loads it)
#   build/sdrom.bin      INT 13h on the SD card (loaded from the card by the boot ROM)
#   build/sdboot.bin     the 1 KB boot ROM -> ../rtl/bootrom/sdboot.hex (built into the bitstream)
all: build/bios.bin build/linkdisk.bin build/sdrom.bin ../rtl/bootrom/sdboot.hex

build:
	mkdir -p build

build/bios.bin: build_bios.sh | build
	./build_bios.sh

build/%.bin: %.asm ../tools/romsum.py | build
	nasm -f bin -o $@ $<
	python3 ../tools/romsum.py $@

build/sdboot.bin: sdboot.asm | build
	nasm -f bin -o $@ $<
	test $$(stat -c %s $@) -eq 1024

# 512 little-endian 16-bit words for the soc's boot ROM ($readmemh)
../rtl/bootrom/sdboot.hex: build/sdboot.bin
	mkdir -p ../rtl/bootrom
	python3 -c "import sys; d=open(sys.argv[1],'rb').read(); open(sys.argv[2],'w').write('\n'.join('%02x%02x'%(d[i+1],d[i]) for i in range(0,len(d),2))+'\n')" $< $@
