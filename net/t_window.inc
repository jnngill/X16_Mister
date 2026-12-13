; NETDRV transport: the NetBridge window at $9FC0 (MiSTer, OSD Network On),
; a byte port onto the shared area the netbridge helper serves
; (MiSTer_NetBridge docs/SOCKETS.md).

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

; ============================================================================
; Installer part
; ============================================================================
.segment "CODE"

; ---- C=1 (and says so) if the window is not there
t_probe:
        lda NET_ID
        cmp #$4E
        bne @no
        lda NET_VER
        cmp #1
        bne @no
        clc
        rts
@no:    ldx #<s_nohw
        ldy #>s_nohw
        jsr print
        sec
        rts

t_init:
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

s_banner:  .byte CR, "NETDRV 1.0 - NETWORK ON DEVICE 2", CR, 0
s_nohw:    .byte "NO NETWORK HARDWARE: SET THE OSD", CR
           .byte "OPTION NETWORK ($9FC0) TO ON.", CR, 0
s_nohelper:.byte "THE NETBRIDGE HELPER IS NOT RUNNING ON", CR
           .byte "THE MISTER (SCRIPTS: NETBRIDGE).", CR, 0


; ============================================================================
; Resident part
; ============================================================================
.segment "RESIDENT"

rxt_lo:     .res NSOCK          ; rx_tail
rxt_hi:     .res NSOCK
txh_lo:     .res NSOCK          ; tx_head
txh_hi:     .res NSOCK

; ---- window pointer: A = low, X = high
setp:   sta NET_AL
        stx NET_AH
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

m_nohelp:  .byte "69,NO HELPER", 0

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

; ---- socket X starts afresh: our counters, and the helper's copies of them
slot_reset:
        stz rxt_lo,x
        stz rxt_hi,x
        stz txh_lo,x
        stz txh_hi,x
        lda #8
        jsr desc_p
        stz NET_D
        stz NET_D
        stz NET_D
        stz NET_D
        rts

; ---- nothing is buffered here: CHROUT puts bytes straight into the ring
sock_flush:
        rts
