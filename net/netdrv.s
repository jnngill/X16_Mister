; NETDRV -- network device for the Commander X16 on MiSTer.
;
; Makes the network a KERNAL device (default 2), so BASIC's own file commands
; work on it:
;
;   OPEN 2,2,0,"TCP:BBS.EXAMPLE.COM:23"   connect           (secondary address 0-14)
;   OPEN 3,2,0,"TCP::6400"                wait for a caller on port 6400
;   OPEN 4,2,0,"HTTP://EXAMPLE.COM/A.TXT" download (HTTPS too) as a stream
;   PRINT#2,..  GET#2,A$  INPUT#2,A$  CLOSE 2
;   OPEN 15,2,15,"STATUS"  then INPUT#15,E,M$,IP$  (also RESOLVE <host>, PING <host>)
;   LOAD "HTTP://EXAMPLE.COM/GAME.PRG",2[,1]
;
; ST after a network operation: $80 the connection could not be made (the
; reason is on channel 15), $40 end of data (the peer closed), $02 STOP
; pressed while waiting.
;
; The hardware is the NetBridge window at $9FC0 (OSD: Network On), a byte port
; onto a shared area in the MiSTer's memory; the netbridge helper on the
; MiSTer's Linux holds the actual connections (MiSTer_NetBridge,
; docs/SOCKETS.md).  This driver runs that protocol through the window.
;
; Layout: the PRG is a BASIC stub plus the installer; the resident part is
; copied to RES (just below $9F00) and BASIC's top of memory is lowered to
; it.  The installer finds the KERNAL's file variables and BASIC's
; top-of-memory pointers by reading the ROM's own code (SETLFS, SETNAM,
; READST, and BASIC's call to MEMTOP), so it is not tied to one ROM release.
;
; Build: cl65 -t none -C netdrv.cfg -o NETDRV.PRG netdrv.s

.setcpu "65C02"
.macpack longbranch
.import __RESIDENT_LOAD__, __RESIDENT_RUN__, __RESIDENT_SIZE__

; ---- NetBridge window
NET_AL  = $9FC0
NET_AH  = $9FC1
NET_D   = $9FC2
NET_ID  = $9FC3
NET_VER = $9FC4

; ---- shared area (docs/SOCKETS.md)
A_ALIVE   = $0A
A_CMDSEQ  = $20
A_CMD     = $21
A_PAYLOAD = $40
A_RSPSEQ  = $C0
A_DESC    = $01      ; descriptors: page $01, socket n at $n0
A_TXRING  = $08      ; pages: socket n at $0800 + n*$200
A_RXRING  = $10      ; socket n at $1000 + n*$800

C_CONNECT = 1
C_LISTEN  = 2
C_HTTPGET = 3
C_CLOSE   = 4
C_RESOLVE = 5
C_STATUS  = 6
C_PING    = 7
C_RESET   = 8

ST_EOF    = 4
ST_ERROR  = 5

; ---- KERNAL
MEMTOP  = $FF99
READST  = $FFB7
SETLFS  = $FFBA
SETNAM  = $FFBD
CHROUT  = $FFD2
RDTIM   = $FFDE
STOP    = $FFE1

IOPEN   = $031A      ; the KERNAL's RAM vectors, C64 order
ICLOSE  = $031C
ICHKIN  = $031E
ICKOUT  = $0320
ICLRCH  = $0322
IBASIN  = $0324
IBSOUT  = $0326
IGETIN  = $032A
ICLALL  = $032C
ILOAD   = $0330

RAMBANK = $00
ROMBANK = $01
BASIC_BANK = 4

; ---- zero page: r14/r15 of the KERNAL ABI, saved and restored around use
zptr    = $1E
zp2     = $20

CR      = $0D
NSOCK   = 4
DEVICE  = 2

; ============================================================================
; BASIC stub: 10 SYS 2061
; ============================================================================
.segment "LOADADDR"
        .word $0801
.segment "EXEHDR"
        .word @next, 10
        .byte $9E, "2061", 0
@next:  .word 0

; ============================================================================
; Installer (runs once from $080D, then BASIC reuses the space)
; ============================================================================
.segment "CODE"

install:
        ldx #<s_banner
        ldy #>s_banner
        jsr print
        ; the window answers?
        lda NET_ID
        cmp #$4E
        bne @nohw
        lda NET_VER
        cmp #1
        beq @hw
@nohw:  ldx #<s_nohw
        ldy #>s_nohw
        jmp print

@hw:    jsr find_rom
        bcc @romok
        ldx #<s_rom
        ldy #>s_rom
        jmp print
@romok: ; already resident (a second run, or after a reset or RESTORE
        ; unhooked it)?  Then hook it again and lower the top again.
        ldx #6
:       lda __RESIDENT_RUN__,x
        cmp res_magic_src,x
        bne @fresh
        dex
        bpl :-
        jsr set_top
        jsr hook
        jsr area_init
        ldx #<s_again
        ldy #>s_again
        jmp print
@fresh:
        ; BASIC's top of memory must still be the stock $9F00
        lda bas_top_hi
        cmp #$9F
        bne @busy
        lda bas_top_lo
        beq @free
@busy:  ldx #<s_busy
        ldy #>s_busy
        jmp print
@free:
        jsr copy_resident
        jsr patch
        jsr set_top
        jsr hook
        jsr area_init
        ldx #<s_ok
        ldy #>s_ok
        jmp print

res_magic_src: .byte "NETDRV1"

; ---- copy the resident part to RES
copy_resident:
        lda #<__RESIDENT_LOAD__
        sta zptr
        lda #>__RESIDENT_LOAD__
        sta zptr+1
        lda #<__RESIDENT_RUN__
        sta zp2
        lda #>__RESIDENT_RUN__
        sta zp2+1
        ldx #>(__RESIDENT_SIZE__ + 255)
        ldy #0
:       lda (zptr),y
        sta (zp2),y
        iny
        bne :-
        inc zptr+1
        inc zp2+1
        dex
        bne :-
        rts

; ---- hook the KERNAL vectors (keeps the old ones from the first time)
hook:   sei
        ldx #0
@v:     lda vec_addr,x          ; address of the vector
        sta zptr
        lda vec_addr+1,x
        sta zptr+1
        ldy #1
        lda (zptr),y            ; already ours? (a hook lives at RES and up)
        cmp #>__RESIDENT_RUN__
        bcc @save
        cmp #$9F
        bcc @set
@save:  dey
        lda (zptr),y
        sta old_vecs,x
        iny
        lda (zptr),y
        sta old_vecs+1,x
@set:   ldy #0
        lda new_vecs,x
        sta (zptr),y
        iny
        lda new_vecs+1,x
        sta (zptr),y
        inx
        inx
        cpx #NVEC*2
        bne @v
        cli
        rts

vec_addr: .word IOPEN, ICLOSE, ICHKIN, ICKOUT, ICLRCH, IBASIN, IBSOUT, IGETIN, ICLALL, ILOAD
new_vecs: .word h_open, h_close, h_chkin, h_ckout, h_clrch, h_basin, h_bsout, h_getin, h_clall, h_load
NVEC = 10

; ---- lower the KERNAL's and BASIC's top of memory to RES
set_top:
        clc
        ldx #<__RESIDENT_RUN__
        ldy #>__RESIDENT_RUN__
        jsr MEMTOP
        ldx #0
@p:     lda bas_ptrs,x          ; address of a pointer byte
        sta zptr
        lda bas_ptrs+1,x
        sta zptr+1
        lda bas_kind,x          ; 0 = low byte, 1 = high byte
        bne @hi
        lda #<__RESIDENT_RUN__
        bra @st
@hi:    lda #>__RESIDENT_RUN__
@st:    sta (zptr)
        inx
        inx
        cpx #8
        bne @p
        rts

; ---- the area: header, then a RESET so no socket is left from before
area_init:
        lda #0
        tax
        jsr setp
        lda #$E7
        sta NET_D               ; +0
        lda #3
        sta NET_D               ; +1 socket mode
        ldx #8
:       stz NET_D               ; +2..+9 stay 0 (no frame-mode NIC)
        dex
        bne :-
        lda #$18
        ldx #0
        jsr setp
        ldx #0
:       lda s_sig,x
        sta NET_D
        inx
        cpx #7
        bne :-
        ; carry on from the sequence number already there
        lda #A_CMDSEQ
        ldx #0
        jsr setp
        lda NET_D
        sta cmdseq
        ; the helper takes up to a second to see the heartbeat
        lda #<90
        ldx #>90
        jsr tmo_start
@w:     jsr helper_ok
        bcc @up
        jsr tmo_tick
        bcc @w
        ldx #<s_nohelper
        ldy #>s_nohelper
        jmp print
@up:    stz cblen
        lda #C_RESET
        ldx #0
        jsr issue
        rts

s_sig:  .byte "MiSTNet"

; ---- find the KERNAL variables and BASIC's top-of-memory pointers; C=1 on failure
find_rom:
        sei
        lda ROMBANK
        pha
        stz ROMBANK
        ; SETLFS: three stores, A -> LA, X -> FA, Y -> SA
        lda #<SETLFS
        ldx #>SETLFS
        jsr jmp_target
        jcs @fail
        jsr stores3
        jcs @fail
        lda reg_a
        sta k_la
        lda reg_a+1
        sta k_la+1
        lda reg_x
        sta k_fa
        lda reg_x+1
        sta k_fa+1
        lda reg_y
        sta k_sa
        lda reg_y+1
        sta k_sa+1
        ; SETNAM: A -> FNLEN, X/Y -> FNADR
        lda #<SETNAM
        ldx #>SETNAM
        jsr jmp_target
        bcs @fail
        jsr stores3
        bcs @fail
        lda reg_a
        sta k_fnlen
        lda reg_a+1
        sta k_fnlen+1
        lda reg_x
        sta k_fnadr
        lda reg_x+1
        sta k_fnadr+1
        lda reg_y
        sta k_fnadr+2
        lda reg_y+1
        sta k_fnadr+3
        ; READST: starts with LDA STATUS
        lda #<READST
        ldx #>READST
        jsr jmp_target
        bcs @fail
        lda (zptr)
        cmp #$AD                ; LDA abs
        bne @zp
        ldy #1
        lda (zptr),y
        sta k_status
        iny
        lda (zptr),y
        sta k_status+1
        bra @basic
@zp:    cmp #$A5                ; LDA zp
        bne @fail
        ldy #1
        lda (zptr),y
        sta k_status
        stz k_status+1
@basic: lda #BASIC_BANK
        sta ROMBANK
        jsr find_memsiz
        bcs @fail
        pla
        sta ROMBANK
        cli
        clc
        rts
@fail:  pla
        sta ROMBANK
        cli
        sec
        rts

; A/X = a jump table entry: zptr = its JMP target; C=1 if not a JMP abs
jmp_target:
        sta zp2
        stx zp2+1
        lda (zp2)
        cmp #$4C
        bne @no
        ldy #1
        lda (zp2),y
        sta zptr
        iny
        lda (zp2),y
        sta zptr+1
        clc
        rts
@no:    sec
        rts

; at zptr: three stores (STA/STX/STY, zp or abs, any order).
; reg_a/reg_x/reg_y = the address each register went to.  C=1 if not so.
stores3:
        ldx #3
@n:     lda (zptr)
        jsr store_kind          ; A = 0/2/4 for A/X/Y, Y = size; C=1 unknown
        bcs @bad
        phx
        tax                     ; X = register offset
        sty ins_size
        ldy #1
        lda (zptr),y
        sta reg_a,x
        lda #0                  ; zero page: high byte 0
        ldy ins_size
        cpy #3
        bne :+
        ldy #2
        lda (zptr),y
:       sta reg_a+1,x
        lda ins_size
        jsr advance
        plx
        dex
        bne @n
        clc
        rts
@bad:   sec
        rts

; opcode A -> A = register offset (0 A, 2 X, 4 Y), Y = instruction size
store_kind:
        ldy #3
        cmp #$8D
        beq @a
        cmp #$8E
        beq @x
        cmp #$8C
        beq @y
        ldy #2
        cmp #$85
        beq @a
        cmp #$86
        beq @x
        cmp #$84
        beq @y
        sec
        rts
@a:     lda #0
        clc
        rts
@x:     lda #2
        clc
        rts
@y:     lda #4
        clc
        rts

; BASIC bank: find "SEC / JSR MEMTOP" and the four stores after it, which set
; MEMSIZ and FRETOP from X (low) and Y (high), with TXA/TYA in between.
find_memsiz:
        lda #$00
        sta zptr
        lda #$C0
        sta zptr+1
@scan:  ldy #0
        lda (zptr),y
        cmp #$38
        bne @next
        iny
        lda (zptr),y
        cmp #$20
        bne @next
        iny
        lda (zptr),y
        cmp #<MEMTOP
        bne @next
        iny
        lda (zptr),y
        cmp #>MEMTOP
        beq @found
@next:  inc zptr
        bne @scan
        inc zptr+1
        lda zptr+1
        cmp #$FF
        bne @scan
        sec
        rts
@found: lda zptr                ; remember where, past the JSR
        sta scan_lo
        lda zptr+1
        sta scan_hi
        lda #4
        jsr advance
        lda #0                  ; what A holds: 0 low (after TXA), 1 high (TYA), $FF unknown
        sta acc_kind
        dec acc_kind
        ldx #0                  ; bas_ptrs index
@ins:   lda (zptr)
        cmp #$8A                ; TXA
        bne :+
        stz acc_kind
        bra @one
:       cmp #$98                ; TYA
        bne :+
        lda #1
        sta acc_kind
        bra @one
:       jsr store_kind
        bcs @bad
        sty ins_size
        cmp #0
        bne @xy
        lda acc_kind            ; STA: what A holds
        bmi @bad
        bra @kind
@xy:    lsr                     ; 2 -> 1 (X = low = 0), 4 -> 2 (Y = high = 1)
        dec a
@kind:  sta bas_kind,x
        ldy #1
        lda (zptr),y
        sta bas_ptrs,x
        lda #0
        ldy ins_size
        cpy #3
        bne :+
        ldy #2
        lda (zptr),y
:       sta bas_ptrs+1,x
        lda ins_size
        jsr advance
        inx
        inx
        cpx #8
        bne @ins
        ; current top, from the first low/high pair found
        jsr read_top
        clc
        rts
@one:   lda #1
        jsr advance
        bra @ins
@bad:   lda scan_lo             ; not this one: scan on
        sta zptr
        lda scan_hi
        sta zptr+1
        jmp @next

advance:
        clc
        adc zptr
        sta zptr
        bcc :+
        inc zptr+1
:       rts

; bas_top_lo/hi = the value BASIC's pointers hold now
read_top:
        ldx #0
@p:     lda bas_ptrs,x
        sta zp2
        lda bas_ptrs+1,x
        sta zp2+1
        lda (zp2)
        ldy bas_kind,x
        bne @hi
        sta bas_top_lo
        bra @n
@hi:    sta bas_top_hi
@n:     inx
        inx
        cpx #8
        bne @p
        rts

; ---- write the KERNAL addresses into the resident code
patch:  lda k_status
        sta pst1+1
        sta pst2+1
        sta pst3+1
        lda k_status+1
        sta pst1+2
        sta pst2+2
        sta pst3+2
        lda k_la
        sta pla_+1
        lda k_la+1
        sta pla_+2
        lda k_fa
        sta pfa+1
        lda k_fa+1
        sta pfa+2
        lda k_sa
        sta psa+1
        lda k_sa+1
        sta psa+2
        lda k_fnlen
        sta pfl+1
        lda k_fnlen+1
        sta pfl+2
        lda k_fnadr
        sta pfn1+1
        lda k_fnadr+1
        sta pfn1+2
        lda k_fnadr+2
        sta pfn2+1
        lda k_fnadr+3
        sta pfn2+2
        rts

; ---- print the zero-terminated string at X/Y
print:  stx zptr
        sty zptr+1
        ldy #0
:       lda (zptr),y
        beq :+
        jsr CHROUT
        iny
        bne :-
:       rts

s_banner:  .byte CR, "NETDRV 1.0 - NETWORK ON DEVICE 2", CR, 0
s_nohw:    .byte "NO NETWORK HARDWARE: SET THE OSD", CR
           .byte "OPTION NETWORK ($9FC0) TO ON.", CR, 0
s_rom:     .byte "UNSUPPORTED ROM.", CR, 0
s_busy:    .byte "THE TOP OF BASIC MEMORY IS ALREADY", CR
           .byte "TAKEN BY ANOTHER PROGRAM.", CR, 0
s_ok:      .byte "READY. TRY: OPEN 15,2,15,", $22, "STATUS", $22, CR, 0
s_again:   .byte "RECONNECTED.", CR, 0
s_nohelper:.byte "THE NETBRIDGE HELPER IS NOT RUNNING ON", CR
           .byte "THE MISTER (SCRIPTS: NETBRIDGE).", CR, 0

k_la:      .word 0
k_fa:      .word 0
k_sa:      .word 0
k_fnlen:   .word 0
k_fnadr:   .word 0, 0
k_status:  .word 0
reg_a:     .word 0
reg_x:     .word 0
reg_y:     .word 0
bas_ptrs:  .res 8
bas_kind:  .res 8
bas_top_lo:.byte 0
bas_top_hi:.byte 0
acc_kind:  .byte 0
ins_size:  .byte 0
scan_lo:   .byte 0
scan_hi:   .byte 0

; ============================================================================
; Resident part
; ============================================================================
.segment "RESIDENT"

res_magic:  .byte "NETDRV1"
netdev:     .byte DEVICE

old_vecs:   .res NVEC*2
old_open    = old_vecs
old_close   = old_vecs+2
old_chkin   = old_vecs+4
old_ckout   = old_vecs+6
old_clrch   = old_vecs+8
old_basin   = old_vecs+10
old_bsout   = old_vecs+12
old_getin   = old_vecs+14
old_clall   = old_vecs+16
old_load    = old_vecs+18

; per socket
f_used:     .res NSOCK          ; open as a file
f_lfn:      .res NSOCK
f_dead:     .res NSOCK          ; the connection never opened
rxt_lo:     .res NSOCK          ; rx_tail
rxt_hi:     .res NSOCK
txh_lo:     .res NSOCK          ; tx_head
txh_hi:     .res NSOCK
c_open:     .byte 0             ; the command channel
c_lfn:      .byte 0
cur_in:     .byte 0             ; 0 none, 1-4 socket+1, $80 command channel
cur_out:    .byte 0
cmdseq:     .byte 0
outc:       .byte 0
tmp:        .byte 0
tmp2:       .byte 0
rxb:        .byte 0
slot:       .byte 0
la_:        .byte 0
sa_:        .byte 0
res_:       .byte 0
lastj:      .byte 0
tmo_lo:     .byte 0
tmo_hi:     .byte 0
zsave:      .res 4
msglen:     .byte 0
msgpos:     .byte 0
msg:        .res 64
cblen:      .byte 0             ; payload being built
cbuf:       .res 128
kblen:      .byte 0             ; command channel input, up to CR
kbuf:       .res 64
ld_lo:      .byte 0             ; LOAD: end address
ld_hi:      .byte 0
bytes_lo:   .byte 0
bytes_hi:   .byte 0

; ---- KERNAL variables, by patched operands (see patch)
get_la:
pla_:   lda $FFFF
        rts
get_fa:
pfa:    lda $FFFF
        rts
get_sa:
psa:    lda $FFFF
        rts
get_fnlen:
pfl:    lda $FFFF
        rts
; zptr = the file name
get_fnadr:
pfn1:   lda $FFFF
        sta zptr
pfn2:   lda $FFFF
        sta zptr+1
        rts
; STATUS |= A
set_st:
pst1:   ora $FFFF
pst2:   sta $FFFF
        rts
clr_st:
pst3:   stz $FFFF
        rts

zp_save:
        ldx #3
:       lda zptr,x
        sta zsave,x
        dex
        bpl :-
        rts
zp_restore:
        ldx #3
:       lda zsave,x
        sta zptr,x
        dex
        bpl :-
        rts

; ---- window pointer: A = low, X = high
setp:   sta NET_AL
        stx NET_AH
        rts

; ---- timeouts in jiffies (A/X = count)
tmo_start:
        sta tmo_lo
        stx tmo_hi
        jsr RDTIM
        sta lastj
        rts
; C=1 once the time is up (clobbers A, X, Y)
tmo_tick:
        jsr RDTIM
        cmp lastj
        beq @no
        sta lastj
        lda tmo_lo
        bne :+
        dec tmo_hi
:       dec tmo_lo
        lda tmo_lo
        ora tmo_hi
        beq @yes
@no:    clc
        rts
@yes:   sec
        rts

; ---- C=0 if the helper serves the area (alive, version 3+)
helper_ok:
        lda #A_ALIVE
        ldx #0
        jsr setp
        lda NET_D
        cmp #$A5
        bne @no
        lda NET_D
        cmp #3
        bcc @no
        clc
        rts
@no:    sec
        rts

; ---- the message channel 15 reads: A/X = a zero-terminated string
set_msg:
        sta @src+1
        stx @src+2
        ldy #0
@src:   lda $FFFF,y
        beq :+
        sta msg,y
        iny
        bra @src
:       sty msglen
        stz msgpos
        rts

m_ok:      .byte "00,OK", 0
m_syntax:  .byte "30,SYNTAX ERROR", 0
m_timeout: .byte "64,TIMEOUT", 0
m_nohelp:  .byte "69,NO HELPER", 0
m_break:   .byte "64,BREAK", 0

; ---- issue a command: A = command, X = socket, payload in cbuf/cblen.
; Waits for the answer (20 s at most, STOP gives up).  Returns A = result,
; C=1 if not 0; the message goes to channel 15.
issue:
        sta tmp
        stx tmp2
        jsr helper_ok
        bcc @go
        lda #<m_nohelp
        ldx #>m_nohelp
        jsr set_msg
        lda #69
        sec
        rts
@go:    lda #A_PAYLOAD
        ldx #0
        jsr setp
        ldy #0
:       cpy cblen
        beq :+
        lda cbuf,y
        sta NET_D
        iny
        bra :-
:       lda #A_CMD
        ldx #0
        jsr setp
        lda tmp
        sta NET_D               ; +$21 command
        lda tmp2
        sta NET_D               ; +$22 socket
        stz NET_D               ; +$23
        lda cblen
        sta NET_D               ; +$24 length
        inc cmdseq
        lda #A_CMDSEQ
        ldx #0
        jsr setp
        lda cmdseq
        sta NET_D               ; go
        lda #<1200
        ldx #>1200
        jsr tmo_start
@wait:  lda #A_RSPSEQ
        ldx #0
        jsr setp
        lda NET_D
        cmp cmdseq
        beq @done
        jsr STOP
        beq @brk
        jsr tmo_tick
        bcc @wait
        lda #<m_timeout
        ldx #>m_timeout
        jsr set_msg
        lda #64
        sec
        rts
@brk:   lda #<m_break
        ldx #>m_break
        jsr set_msg
        lda #2
        jsr set_st
        lda #64
        sec
        rts
@done:  lda NET_D               ; +$C1 result (same word: one snapshot)
        sta res_
        lda NET_D               ; +$C2 length
        cmp #61
        bcc :+
        lda #60
:       sta msglen
        lda NET_D               ; +$C3
        ldy #0
:       cpy msglen
        beq :+
        lda NET_D
        sta msg,y
        iny
        bra :-
:       stz msgpos
        lda res_
        cmp #1                  ; C=1 if not 0
        rts

; ---- descriptor of socket X: pointer to +A (A = offset in the descriptor)
desc_p: sta tmp
        txa
        asl
        asl
        asl
        asl
        ora tmp
        phx
        ldx #A_DESC
        jsr setp
        plx
        rts

; ---- data available on socket X: Z=0 if some.  A = descriptor state.
; Reads state, error and rx_head in one go; leaves the count in tmp/tmp2.
rx_avail:
        lda #0
        jsr desc_p
        lda NET_D               ; state
        sta res_
        lda NET_D               ; error
        lda NET_D               ; rx_head
        sec
        sbc rxt_lo,x
        sta tmp
        lda NET_D
        sbc rxt_hi,x
        sta tmp2
        lda res_
        ldy tmp
        bne :+
        ldy tmp2
:       rts

; ---- one byte from socket X's RX ring (some must be there) -> A
rx_byte:
        ; ring pointer: $1000 + X*$800 + (tail & $7FF)
        lda rxt_hi,x
        and #$07
        sta tmp
        txa
        asl
        asl
        asl
        ora tmp
        clc
        adc #A_RXRING
        phx
        tax
        pla
        pha
        tay                     ; Y = socket
        lda rxt_lo,y
        jsr setp
        lda NET_D
        sta rxb
        plx
        ; tail + 1, low byte first
        inc rxt_lo,x
        bne :+
        inc rxt_hi,x
:       lda #8
        jsr desc_p
        lda rxt_lo,x
        sta NET_D
        lda rxt_hi,x
        sta NET_D
        lda rxb
        rts

; ---- socket X: next byte, not waiting.  C=0 and A = byte, or C=1 if none
; (and ST gets $40 at the end of the data).
sock_get:
        jsr rx_avail
        beq @none
        jsr rx_byte
        clc
        rts
@none:  cmp #ST_EOF
        beq @end
        cmp #ST_ERROR
        beq @end
        lda f_dead,x
        bne @end
        sec
        rts
@end:   lda #$40
        jsr set_st
        sec
        rts

; ---- socket X: next byte, waiting for it.  At the end of the data, or on
; STOP, a CR (so INPUT# ends) with ST set.
sock_getw:
@w:     jsr sock_get
        bcc @got
        jsr READST_raw
        and #$40
        bne @cr
        phx
        jsr STOP
        beq @stop
        plx
        bra @w
@stop:  plx
        lda #2
        jsr set_st
@cr:    lda #CR
@got:   rts

READST_raw:
        lda #0
        jmp set_st              ; ORA 0: A = STATUS

; ---- socket X: send A, waiting for room.  Dropped if the socket is gone.
sock_put:
        sta outc
@w:     lda f_dead,x
        bne @drop
        lda #4                  ; tx_tail
        jsr desc_p
        lda txh_lo,x
        sec
        sbc NET_D
        sta tmp
        lda txh_hi,x
        sbc NET_D
        cmp #>512               ; used < 512 ?
        bcc @room
        ; full: is it still alive?
        lda #0
        jsr desc_p
        lda NET_D
        cmp #ST_EOF
        bcs @drop
        phx
        jsr STOP
        beq @stop
        plx
        bra @w
@stop:  plx
        lda #2
        jsr set_st
@drop:  rts
@room:  ; $0800 + X*$200 + (head & $1FF)
        lda txh_hi,x
        and #$01
        sta tmp
        txa
        asl
        ora tmp
        ora #A_TXRING
        phx
        pha
        lda txh_lo,x
        plx
        jsr setp
        plx
        lda outc
        sta NET_D
        inc txh_lo,x
        bne :+
        inc txh_hi,x
:       lda #$0A                ; tx_head, low byte first
        jsr desc_p
        lda txh_lo,x
        sta NET_D
        lda txh_hi,x
        sta NET_D
        rts

; ---- A = logical file number: C=1 if it is ours, Y = socket or $80 (channel 15)
find_lfn:
        ldy c_open
        beq @socks
        cmp c_lfn
        bne @socks
        ldy #$80
        sec
        rts
@socks: ldy #NSOCK-1
:       pha
        lda f_used,y
        beq @nx
        pla
        cmp f_lfn,y
        beq @yes
        bra @nx2
@nx:    pla
@nx2:   dey
        bpl :-
        clc
        rts
@yes:   sec
        rts

; ============================================================================
; KERNAL hooks
; ============================================================================

; ---- OPEN
h_open:
        jsr get_fa
        cmp netdev
        beq :+
        jmp (old_open)
:       phx
        phy
        jsr zp_save
        jsr get_la
        sta la_
        jsr find_lfn
        bcc :+
        lda #2                  ; FILE OPEN
        bra @err
:       jsr get_sa
        sta sa_
        ; the name into cbuf
        jsr get_fnadr
        jsr get_fnlen
        cmp #127
        bcc :+
        lda #127
:       sta cblen
        ldy #0
:       cpy cblen
        beq :+
        lda (zptr),y
        sta cbuf,y
        iny
        bra :-
:       jsr clr_st
        lda sa_
        cmp #15
        bne @data
        ; the command channel
        lda c_open
        beq :+
        lda #2
        bra @err
:       lda #1
        sta c_open
        lda la_
        sta c_lfn
        lda cblen               ; OPEN 15,2,15,"STATUS": run it now;
                                ; with no command the last message stays
        beq @ok
        ldy #0
:       lda cbuf,y
        sta kbuf,y
        iny
        cpy cblen
        bne :-
        sty kblen
        jsr run_kcmd
        bra @ok
@data:  ldx #0                  ; a free socket
:       lda f_used,x
        beq @free
        inx
        cpx #NSOCK
        bne :-
        lda #1                  ; TOO MANY FILES
@err:   pha
        jsr zp_restore
        pla
        ply
        plx
        sec
        rts
@free:  stx slot
        lda #1
        sta f_used,x
        lda la_
        sta f_lfn,x
        stz f_dead,x
        stz rxt_lo,x
        stz rxt_hi,x
        stz txh_lo,x
        stz txh_hi,x
        lda #8                  ; our counters in the area start at 0 too
        jsr desc_p
        stz NET_D
        stz NET_D
        stz NET_D
        stz NET_D
        jsr open_kind           ; A = command, cbuf = payload; C=1 bad name
        bcs @bad
        ldx slot
        jsr issue
        bcc @ok
@fail:  ldx slot
        lda #1
        sta f_dead,x
        lda #$80
        jsr set_st
@ok:    jsr zp_restore
        ply
        plx
        clc
        rts
@bad:   lda #<m_syntax
        ldx #>m_syntax
        jsr set_msg
        bra @fail

; cbuf = the file name -> A = command and cbuf = its payload; C=1 if unknown
open_kind:
        ldy #0
        jsr up_at
        cmp #'T'
        bne @http
        iny
        jsr up_at
        cmp #'C'
        bne @bad
        iny
        jsr up_at
        cmp #'P'
        bne @bad
        iny
        lda cbuf,y
        cmp #':'
        bne @bad
        ; drop "TCP:"
        ldx #0
        ldy #4
:       cpy cblen
        beq :+
        lda cbuf,y
        sta cbuf,x
        inx
        iny
        bra :-
:       stx cblen
        cpx #0
        beq @bad
        lda cbuf
        cmp #':'
        bne :+
        lda #C_LISTEN
        clc
        rts
:       lda #C_CONNECT
        clc
        rts
@http:  cmp #'H'
        bne @bad
        iny
        jsr up_at
        cmp #'T'
        bne @bad
        lda #C_HTTPGET          ; the whole URL
        clc
        rts
@bad:   sec
        rts

; cbuf,Y as an upper-case letter, whichever case mode it was typed in
up_at:  lda cbuf,y
        and #$7F
        cmp #$61
        bcc :+
        cmp #$7B
        bcs :+
        sbc #$1F                ; C=0 here: subtracts $20
:       rts

; ---- CLOSE (A = logical file number)
h_close:
        jsr find_lfn
        bcs :+
        jmp (old_close)
:       phx
        phy
        cpy #$80
        bne @sock
        stz c_open
        lda cur_in
        bpl :+
        stz cur_in
:       lda cur_out
        bpl @done
        stz cur_out
        bra @done
@sock:  tya
        tax
        jsr close_sock
@done:  ply
        plx
        clc
        rts

; socket X: CLOSE it in the helper and forget it
close_sock:
        stz f_used,x
        txa
        inc a
        cmp cur_in
        bne :+
        stz cur_in
:       cmp cur_out
        bne :+
        stz cur_out
:       stz cblen
        lda #C_CLOSE
        jmp issue

; ---- CHKIN (X = logical file number)
h_chkin:
        txa
        phy
        jsr find_lfn
        bcs :+
        stz cur_in              ; another device's file takes over
        ply
        jmp (old_chkin)
:       tya
        bmi :+
        inc a
:       sta cur_in
        ply
        clc
        rts

; ---- CHKOUT (X = logical file number)
h_ckout:
        txa
        phy
        jsr find_lfn
        bcs :+
        stz cur_out
        ply
        jmp (old_ckout)
:       tya
        bmi :+
        inc a
:       sta cur_out
        ply
        clc
        rts

; ---- CLRCHN: a command typed without a CR runs now, as on a disk drive
h_clrch:
        lda cur_out
        bpl :+
        lda kblen
        beq :+
        phx
        phy
        jsr zp_save
        jsr run_kcmd
        jsr zp_restore
        ply
        plx
:       stz cur_in
        stz cur_out
        jmp (old_clrch)

; ---- CHRIN
h_basin:
        lda cur_in
        bne :+
        jmp (old_basin)
:       phx
        phy
        bmi @msg
        tax
        dex
        jsr sock_getw
        bra @out
@msg:   jsr msg_get
@out:   ply
        plx
        clc
        rts

; ---- GETIN
h_getin:
        lda cur_in
        bne :+
        jmp (old_getin)
:       phx
        phy
        bmi @msg
        tax
        dex
        jsr sock_get
        bcc @out
        lda #0                  ; nothing yet: GET# gives ""
        bra @out
@msg:   jsr msg_get
@out:   ply
        plx
        clc
        rts

; channel 15: the message, then CR with ST=$40; after that it reads 00,OK
msg_get:
        ldy msgpos
        cpy msglen
        bcs @end
        lda msg,y
        inc msgpos
        rts
@end:   lda #<m_ok
        ldx #>m_ok
        jsr set_msg
        lda #$40
        jsr set_st
        lda #CR
        rts

; ---- CHROUT
h_bsout:
        sta outc
        lda cur_out
        bne :+
        lda outc
        jmp (old_bsout)
:       phx
        phy
        bmi @cmd
        tax
        dex
        lda outc
        jsr sock_put
        bra @out
@cmd:   lda outc
        cmp #CR
        beq @run
        ldy kblen
        cpy #63
        bcs @out
        sta kbuf,y
        inc kblen
        bra @out
@run:   jsr zp_save
        jsr run_kcmd
        jsr zp_restore
@out:   ply
        plx
        lda outc
        clc
        rts

; ---- CLALL: our files go too
h_clall:
        phx
        phy
        ldx #NSOCK-1
:       lda f_used,x
        beq :+
        phx
        jsr close_sock
        plx
:       dex
        bpl :--
        stz c_open
        stz cur_in
        stz cur_out
        ply
        plx
        jmp (old_clall)

; ---- a channel 15 command in kbuf/kblen: RESOLVE, STATUS (or IFCONFIG),
; PING, RESET.  The first letter decides; the argument follows a space.
run_kcmd:
        lda kblen
        beq @none
        lda kbuf
        and #$7F
        ldx #C_RESOLVE
        cmp #'R'
        bne :+
        lda kblen               ; "RESET" vs "RESOLVE": the fourth letter
        cmp #4
        bcc @go
        lda kbuf+3
        and #$7F
        cmp #'E'
        bne @go
        ldx #C_RESET
        bra @go
:       ldx #C_STATUS
        cmp #'S'
        beq @go
        cmp #'I'
        beq @go
        ldx #C_PING
        cmp #'P'
        beq @go
        lda #<m_syntax
        ldx #>m_syntax
        jsr set_msg
        bra @none
@go:    stx tmp2
        ; the argument: after the first space
        ldy #0
:       cpy kblen
        beq @arg
        lda kbuf,y
        iny
        cmp #' '
        bne :-
@arg:   ldx #0
:       cpy kblen
        beq :+
        lda kbuf,y
        sta cbuf,x
        inx
        iny
        bra :-
:       stx cblen
        lda tmp2
        cmp #C_RESET
        bne :+
        ; RESET closes every socket: forget our files too
        ldx #NSOCK-1
@f:     stz f_used,x
        dex
        bpl @f
        stz cur_in
:       lda tmp2
        ldx #0
        jsr issue
@none:  stz kblen
        rts

; ---- LOAD (A = 0 load, X/Y = address).  Only HTTP(S) URLs, loads to RAM.
h_load:
        sta tmp
        jsr get_fa
        cmp netdev
        beq :+
        lda tmp
        jmp (old_load)
:       lda tmp
        beq :+
        lda #9                  ; VERIFY / VRAM: ILLEGAL DEVICE
        sec
        rts
:       stx ld_lo
        sty ld_hi
        jsr zp_save
        jsr clr_st
        ldx #0                  ; a free socket
:       lda f_used,x
        beq :+
        inx
        cpx #NSOCK
        bne :-
        lda #1                  ; TOO MANY FILES
        jmp @err
:       stx slot
        stz rxt_lo,x
        stz rxt_hi,x
        lda #8
        jsr desc_p
        stz NET_D
        stz NET_D
        stz NET_D
        stz NET_D
        ; the URL
        jsr get_fnadr
        jsr get_fnlen
        cmp #127
        bcc :+
        lda #127
:       sta cblen
        ldy #0
:       cpy cblen
        beq :+
        lda (zptr),y
        sta cbuf,y
        iny
        bra :-
:       jsr open_kind
        bcs @nf
        cmp #C_HTTPGET
        bne @nf
        ldx slot
        jsr issue
        bcc @hdr
        jsr @closeit
@nf:    lda #4                  ; FILE NOT FOUND
        jmp @err

        ; the load address: SA 0 = X/Y (skip the file's), 1 = the file's,
        ; 2 = X/Y with no address in the file
@hdr:   jsr get_sa
        cmp #2
        beq @dest
        ldx slot
        jsr sock_getw
        sta zp2
        jsr READST_raw
        and #$42
        jne @short
        ldx slot
        jsr sock_getw
        sta zp2+1
        jsr READST_raw
        and #$42
        jne @short
        jsr get_sa
        cmp #1
        bne @dest
        lda zp2
        sta ld_lo
        lda zp2+1
        sta ld_hi
@dest:  lda ld_lo
        sta zptr
        lda ld_hi
        sta zptr+1
        stz bytes_lo
        stz bytes_hi

        ; the data
@more:  ldx slot
        jsr rx_avail
        bne @copy
        cmp #ST_EOF
        beq @end
        cmp #ST_ERROR
        beq @short
        jsr STOP
        bne @more
        jsr @closeit
        lda #30                 ; BREAK
        jmp @err
@copy:  ; tmp/tmp2 = bytes waiting; take what is up to the ring's end
        ldx slot
        jsr rx_byte             ; (simple and safe: a byte at a time)
        ; RAM below RES only; HiRAM continues into the next bank at $C000
        ldy zptr+1
        cpy #>__RESIDENT_RUN__
        bcc @st
        cpy #$A0
        bcs @st
        jsr @closeit
        lda #16                 ; OUT OF MEMORY
        jmp @err
@st:    sta (zptr)
        inc zptr
        bne @more
        inc zptr+1
        lda zptr+1
        cmp #$C0
        bne @more
        lda ld_hi               ; only when the load started in HiRAM
        cmp #$A0
        bcc @more
        lda #$A0
        sta zptr+1
        inc RAMBANK
        bra @more
@end:   jsr @closeit
        ldx zptr
        ldy zptr+1
        jsr clr_st
        jsr zp_restore_xy
        clc
        rts
@short: jsr @closeit
        lda #4
@err:   pha
        jsr zp_restore
        pla
        sec
        rts
@closeit:
        ldx slot
        stz f_used,x
        stz cblen
        lda #C_CLOSE
        jmp issue

; zp_restore keeping X/Y
zp_restore_xy:
        phx
        phy
        jsr zp_restore
        ply
        plx
        rts

res_end:
