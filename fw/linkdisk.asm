; linkdisk.asm - option ROM: INT 13h hard disk 80h served over the link-disk mailbox (2B0h)
;
; The mailbox (rtl/chipset/linkdisk.v) takes {command, LBA, count, physical buffer address};
; whatever serves it (the simulation testbench, or the host through the debug bridge) moves the
; sectors in PC memory directly and clears busy. Geometry is fixed at build time
; (-DCYLS/-DHEADS/-DSPT); the defaults fit ELKS's hd32mbr images: 64 x 16 x 63.
;
; Init (called by the BIOS POST at C800:0003): if the mailbox answers "OC", move the old INT 13h
; to INT 40h (the XT hard-disk convention, so floppy calls still work), install ours, point INT
; 41h at a parameter table and count one more hard disk in 0040:0075.
;
; Build: nasm -f bin -o linkdisk.bin linkdisk.asm, then tools/romsum.py fixes the checksum.

        cpu     8086
        bits    16
        org     0

%ifndef CYLS
%define CYLS    64
%endif
%ifndef HEADS
%define HEADS   16
%endif
%ifndef SPT
%define SPT     63
%endif

MB_CMD          equ     2B0h
MB_STATUS       equ     2B1h
MB_LBA          equ     2B2h
MB_COUNT        equ     2B6h
MB_ADDR         equ     2B8h
MB_ID           equ     2BEh

ROM_BLOCKS      equ     4               ; 4 x 512 = 2 KB

        db      55h, 0AAh, ROM_BLOCKS
        jmp     near init

; Fixed disk parameter table (INT 41h points here)
fdpt:   dw      CYLS
        db      HEADS
        dw      0, 0FFFFh
        db      0, 0, 0
        dw      0FFFFh
        db      SPT, 0

banner: db      'onechip8088 link disk: ', 0
crlf:   db      13, 10, 0

; ---------------------------------------------------------------------------------- init
init:
        push    ax
        push    bx
        push    dx
        push    si
        push    ds
        push    es

        mov     dx, MB_ID
        in      al, dx
        cmp     al, 'O'
        jne     .done
        inc     dx
        in      al, dx
        cmp     al, 'C'
        jne     .done

        xor     ax, ax
        mov     ds, ax
        cli
        mov     ax, [13h*4]                     ; old INT 13h -> INT 40h
        mov     [40h*4], ax
        mov     ax, [13h*4+2]
        mov     [40h*4+2], ax
        mov     word [13h*4], int13
        mov     [13h*4+2], cs
        mov     word [41h*4], fdpt
        mov     [41h*4+2], cs
        sti
        inc     byte [0475h]                    ; one more hard disk

        mov     si, banner
        call    puts
        mov     ax, CYLS * HEADS * SPT / 2048   ; size in MB
        call    putdec
        mov     al, 'M'
        call    putc
        mov     al, 'B'
        call    putc
        mov     si, crlf
        call    puts
.done:
        pop     es
        pop     ds
        pop     si
        pop     dx
        pop     bx
        pop     ax
        retf

puts:   cs lodsb                                ; DS-independent: strings are in the ROM
        or      al, al
        jz      .r
        call    putc
        jmp     puts
.r:     ret

putc:   push    ax
        push    bx
        mov     ah, 0Eh
        mov     bx, 0007h
        int     10h
        pop     bx
        pop     ax
        ret

putdec: push    ax                              ; AX, unsigned decimal
        push    cx
        push    dx
        xor     cx, cx
.d:     xor     dx, dx
        mov     bx, 10
        div     bx
        push    dx
        inc     cx
        or      ax, ax
        jnz     .d
.p:     pop     ax
        add     al, '0'
        call    putc
        loop    .p
        pop     dx
        pop     cx
        pop     ax
        ret

; ---------------------------------------------------------------------------------- INT 13h
int13:
        cmp     dl, 80h
        je      .ours
        int     40h                             ; not our drive: the BIOS floppy code
        retf    2                               ; keep its flags (CF)
.ours:
        sti
        cmp     ah, 02h
        je      fn_rw
        cmp     ah, 03h
        je      fn_rw
        cmp     ah, 08h
        je      fn_params
        cmp     ah, 15h
        je      fn_type
        cmp     ah, 01h
        je      fn_status
        cmp     ah, 41h                         ; no EDD extensions
        je      fn_bad
        cmp     ah, 16h                         ; 04 verify, 00/0C/0D/10/11/14 no-ops
        jb      ok
fn_bad:
        mov     ah, 01h                         ; invalid function
        jmp     fail

fn_status:
        xor     ah, ah
        jmp     ok_ah

ok:     xor     ah, ah
ok_ah:  push    bp
        mov     bp, sp
        and     byte [bp+6], 0FEh               ; clear CF in the caller's flags
        pop     bp
        iret

fail:   push    bp
        mov     bp, sp
        or      byte [bp+6], 01h                ; set CF
        pop     bp
        iret

; AH=08h: CH = max cylinder low, CL = (max cylinder high << 6) | sectors,
;         DH = max head, DL = drives
fn_params:
        mov     ch, (CYLS - 1) & 0FFh
        mov     cl, (((CYLS - 1) >> 2) & 0C0h) | SPT
        mov     dh, HEADS - 1
        mov     dl, 1
        xor     ax, ax
        jmp     ok_ah

; AH=15h: AH = 3 (fixed disk), CX:DX = sectors
fn_type:
        mov     cx, (CYLS * HEADS * SPT) >> 16
        mov     dx, (CYLS * HEADS * SPT) & 0FFFFh
        mov     ah, 03h
        jmp     ok_ah

; AH=02h/03h: AL sectors, CH cylinder low, CL[7:6] cylinder high, CL[5:0] sector,
;             DH head, ES:BX buffer
fn_rw:
        push    bx
        push    cx
        push    dx
        push    si
        push    di
        push    ax                              ; [sp] = AX (AL = count, AH = function)

        ; LBA = (cyl * HEADS + head) * SPT + sector - 1
        mov     si, ax
        mov     al, cl
        and     ax, 00C0h
        shl     ax, 1
        shl     ax, 1
        mov     al, ch                          ; AX = cylinder
        mov     di, dx                          ; DI: DH = head
        mov     dx, HEADS
        mul     dx                              ; DX:AX = cyl * HEADS (fits in AX)
        mov     dx, di
        mov     dl, dh
        xor     dh, dh
        add     ax, dx                          ; + head
        mov     dx, SPT
        mul     dx                              ; DX:AX = (cyl * HEADS + head) * SPT
        and     cx, 003Fh
        dec     cx
        add     ax, cx
        adc     dx, 0                           ; DX:AX = LBA
        mov     cx, ax                          ; keep LBA low in CX, high in DI
        mov     di, dx

        mov     dx, MB_LBA
        mov     al, cl
        out     dx, al
        inc     dx
        mov     al, ch
        out     dx, al
        inc     dx
        mov     ax, di
        out     dx, al
        inc     dx
        mov     al, ah
        out     dx, al

        mov     ax, si                          ; count
        mov     dx, MB_COUNT
        out     dx, al

        ; physical address = ES * 16 + BX (20 bits)
        mov     ax, es
        mov     cl, 4
        rol     ax, cl
        mov     cx, ax
        and     ax, 0FFF0h
        and     cx, 000Fh
        add     ax, bx
        adc     cx, 0
        mov     dx, MB_ADDR
        out     dx, al
        inc     dx
        mov     al, ah
        out     dx, al
        inc     dx
        mov     al, cl
        out     dx, al

        mov     ax, si
        mov     al, ah                          ; 02 read / 03 write
        mov     dx, MB_CMD
        out     dx, al

        mov     dx, MB_STATUS
.wait:  in      al, dx
        test    al, 01h
        jnz     .wait

        test    al, 80h
        pop     ax
        pop     di
        pop     si
        pop     dx
        pop     cx
        pop     bx
        jnz     .err
        jmp     ok                              ; AL = sectors transferred (as requested)
.err:   mov     ah, 04h                         ; sector not found
        mov     al, 0
        jmp     fail

        times   ROM_BLOCKS * 512 - 1 - ($ - $$) db 0FFh
        db      0                               ; checksum byte, fixed by tools/romsum.py
