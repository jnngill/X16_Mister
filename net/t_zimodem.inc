; NETDRV transport: Zimodem on a serial card -- the TexElec Commander X16
; Serial & Network card (TL16C2550 UART, ESP32 running Zimodem), or any
; 16550-type UART wired to a Zimodem modem with RTS/CTS.
;
; The modem runs in command mode with packets (Zimodem's own protocol):
;   ATC"host:port"  -> CONNECT n          a connection, id n
;   ATCn / ATTn + n bytes -> OK           send on connection n
;   ATHn, ATA<port>, ATN0, ATI2, AT+PING"host", AT&G"url"
; and data arrives as  [ id length crc ] CR  then the bytes,  NO CARRIER n
; once a connection is closed and drained.  Flow control is RTS/CTS in
; hardware both ways (AT&K3 on the modem, auto-RTS/CTS on the UART), so the
; modem simply waits while BASIC is not reading.
;
; Received data goes into a 256-byte ring per socket; a packet for a socket
; whose ring is full waits in the UART, which holds up everything behind it:
; read the sockets you open.

.ifndef UART
UART = $9FE0                    ; the card's default: IO7, first port
.endif
U_DATA  = UART+0                ; RBR/THR, DLL with DLAB
U_IER   = UART+1                ; DLM with DLAB
U_FCR   = UART+2
U_LCR   = UART+3
U_MCR   = UART+4
U_LSR   = UART+5
U_SCR   = UART+7
DIVISOR = 8                     ; 14.7456 MHz / 16 / 115200

RINGS   = $9B00                 ; socket n's receive ring: RINGS + n*256
TXMAX   = 128
LBMAX   = 40
LF      = $0A

; parser states
PS_LINE = 0                     ; a text line (or the start of a packet)
PS_HDR  = 1                     ; inside [ ... ]
PS_EOL  = 2                     ; the end of line after the header
PS_BODY = 3                     ; the packet's bytes

; what a command got back
R_OK    = 1
R_ERR   = 2
R_NOANS = 3
R_CONN  = 4                     ; CONNECT n
R_DATA  = 5                     ; AT&G: the download's header

; ============================================================================
; Installer part
; ============================================================================
.segment "CODE"

; ---- C=1 (and says so) if there is no UART: its scratch register keeps a value
t_probe:
        lda #$A5
        sta U_SCR
        lda U_SCR
        cmp #$A5
        bne @no
        lda #$5A
        sta U_SCR
        lda U_SCR
        cmp #$5A
        bne @no
        clc
        rts
@no:    ldx #<s_nohw
        ldy #>s_nohw
        jsr print
        sec
        rts

; ---- the modem: set it up (says so if it does not answer)
t_init:
        jsr z_init
        bcc :+
        ldx #<s_nomodem
        ldy #>s_nomodem
        jmp print
:       rts

s_banner:  .byte CR, "NETDRV 1.0 (ZIMODEM) - NETWORK ON DEVICE 2", CR, 0
s_nohw:    .byte "NO SERIAL CARD AT $", .sprintf("%04X", UART), CR, 0
s_nomodem: .byte "THE MODEM DOES NOT ANSWER AT 115200", CR
           .byte "BAUD (ZIMODEM, RTS/CTS).", CR, 0

; ============================================================================
; Resident part
; ============================================================================
.segment "RESIDENT"

z_idl:      .res NSOCK          ; the modem's connection id, 0 = none yet
z_idh:      .res NSOCK
z_st:       .res NSOCK          ; 0 open, ST_EOF once the peer has closed
z_lis:      .res NSOCK          ; waiting for a caller
rh:         .res NSOCK          ; ring head (the parser)
rt:         .res NSOCK          ; ring tail (the reader)
z_ok:       .byte 0             ; the modem is set up
zcurl:      .byte 0             ; the modem's current connection (0 unknown)
zcurh:      .byte 0
g_wait:     .byte 0             ; an AT&G download is under way
g_slot:     .byte $FF           ; ... for this socket ($FF: nobody's)
swallow:    .byte 0             ; OKs still to come that answer no command
kill_lis:   .byte 0             ; to do: stop listening
kill_l:     .byte 0             ; to do: hang up this connection
kill_h:     .byte 0
w_conn:     .byte 0             ; a CONNECT now answers the command
r_code:     .byte 0             ; the answer (R_*), 0 none yet
r_idl:      .byte 0
r_idh:      .byte 0
p_state:    .byte 0
p_slot:     .byte 0             ; where the packet's bytes go ($FF: away)
p_isg:      .byte 0             ; the packet is the AT&G download
p_cnt:      .res 3              ; bytes still to come
p_nidx:     .byte 0             ; the header number being read (0 id, 1 length, 2 crc)
p_dig:      .byte 0             ; digits seen in it
p_num:      .res 9              ; the header numbers, 3 bytes each
lblen:      .byte 0
lbuf:       .res LBMAX
ilen:       .byte 0             ; the last line that was not a result (ATI2)
ibuf:       .res 16
txlen:      .byte 0             ; output being collected for tx_slot
tx_slot:    .byte 0
txbuf:      .res TXMAX
zs:         .byte 0             ; scratch: socket
za:         .byte 0             ; scratch: command
zt:         .byte 0             ; scratch: start jiffy (PING)
dl:         .byte 0             ; a 16-bit number
dh:         .byte 0
dd:         .res 5              ; its digits
; the parser's own (it runs inside u_putc, between a command's bytes)
pl:         .byte 0             ; a number from a line
ph:         .byte 0
ps:         .res 5              ; scratch
zh:         .byte 0             ; z_hello's tries

; ---- the UART: 115200 8N1, FIFOs (trigger 8), auto RTS/CTS; then the modem
; answers and is set up.  C=1 if it does not answer.
z_init:
        lda #$80
        sta U_LCR
        lda #DIVISOR
        sta U_DATA
        stz U_IER
        lda #$03
        sta U_LCR
        stz U_IER
        lda #$87
        sta U_FCR
        lda #$23                ; DTR, RTS, auto flow control
        sta U_MCR
        jsr z_forget
        jsr z_hello
        bcc @cfg
        ; perhaps on line to somewhere: +++ with a second of quiet each side
        jsr z_quiet
        lda #'+'
        jsr u_putc
        lda #'+'
        jsr u_putc
        lda #'+'
        jsr u_putc
        jsr z_quiet
        jsr z_hello
        bcs @fail
@cfg:   ; verbose long results, CR line ends, answer at once, packets with
        ; plain binary headers, RTS/CTS with packets flowing; then hang up
        ; everything and stop listening
        lda #<at_cfg
        ldx #>at_cfg
        jsr at_str
        jsr at_wait20
        bcs @fail
        cmp #R_OK
        bne @fail
        lda #1
        sta z_ok
        clc
        rts
@fail:  stz z_ok
        sec
        rts

at_hello: .byte "E0V1Q0", 0
at_cfg:   .byte "V1X1Q0R0S0=1S45=0&K3HN0", 0

; C=0 if the modem says OK to ATE0V1Q0 (twice, a second each)
z_hello:
        lda #2
        sta zh
@try:   lda #<at_hello
        ldx #>at_hello
        jsr at_str
        lda #60
        ldx #0
        jsr at_wait
        bcs @again
        cmp #R_OK
        beq @ok
@again: dec zh
        bne @try
        sec
        rts
@ok:    clc
        rts

; about a second and a quarter, throwing away what comes
z_quiet:
        lda #75
        ldx #0
        jsr tmo_start
@w:     lda U_LSR
        lsr
        bcc :+
        lda U_DATA
:       jsr tmo_tick
        bcc @w
        stz lblen
        rts

; every socket and the parser forget the modem's state
z_forget:
        ldx #NSOCK-1
:       jsr slot_reset
        dex
        bpl :-
        stz p_state
        stz lblen
        stz swallow
        stz g_wait
        lda #$FF
        sta g_slot
        stz kill_lis
        stz kill_l
        stz kill_h
        stz zcurl
        stz zcurh
        stz txlen
        rts

; ---- socket X starts afresh
slot_reset:
        stz z_idl,x
        stz z_idh,x
        stz z_st,x
        stz z_lis,x
        stz rh,x
        stz rt,x
        rts

; ============================================================================
; Sending
; ============================================================================

; ---- A to the modem; what arrives meanwhile is taken in
u_putc:
        pha
@w:     lda U_LSR
        and #$20
        bne @go
        phx
        phy
        jsr pump
        ply
        plx
        bra @w
@go:    pla
        sta U_DATA
        rts

u_cr:   lda #CR
        bra u_putc

; ---- "AT" and the zero-terminated string at A/X, then CR (r_code cleared)
at_str:
        sta @src+1
        stx @src+2
        jsr at_begin
        ldy #0
@src:   lda $FFFF,y
        beq u_cr
        jsr u_putc
        iny
        bra @src

; "AT", with no answer yet
at_begin:
        stz r_code
        lda #'A'
        jsr u_putc
        lda #'T'
        bra u_putc

; ---- cbuf from Y on, PETSCII as typed -> ASCII (unshifted letters are lower
; case), control codes left out; the same as the NetBridge helper does
u_cbuf:
@n:     cpy cblen
        beq @rts
        lda cbuf,y
        iny
        cmp #$41
        bcc @put
        cmp #$5B
        bcs :+
        ora #$20                ; A-Z -> a-z
        bra @put
:       cmp #$61
        bcc @put
        cmp #$7B
        bcs :+
        and #$DF                ; a-z -> A-Z
        bra @put
:       cmp #$7F
        bcc @put
        cmp #$C1
        bcc @skip
        cmp #$DB
        bcs @skip
        and #$7F                ; shifted letters -> A-Z
@put:   cmp #$20
        bcc @skip
        cmp #$7F
        bcs @skip
        cmp #$22                ; a quote would end the string
        beq @skip
        jsr u_putc
@skip:  bra @n
@rts:   rts

; ---- dl/dh in decimal
u_dec:
        jsr dec_digits          ; dd = digits, X = how many
@o:     dex
        bmi @rts
        lda dd,x
        jsr u_putc
        bra @o
@rts:   rts

; dl/dh -> dd (ASCII, lowest digit first), X = count (dl/dh are used up)
dec_digits:
        ldx #0
@d:     ldy #16                 ; dl/dh /= 10, A = remainder
        lda #0
@b:     asl dl
        rol dh
        rol a
        cmp #10
        bcc :+
        sbc #10
        inc dl
:       dey
        bne @b
        ora #'0'
        sta dd,x
        inx
        lda dl
        ora dh
        bne @d
        rts

; ---- wait for the answer: C=0 and A = R_*, or C=1 and A = 0 (time up) or
; $FF (STOP).  A/X = jiffies.
at_wait20:
        lda #<1200
        ldx #>1200
at_wait:
        jsr tmo_start
@w:     jsr pump
        lda r_code
        bne @got
        jsr STOP
        beq @brk
        jsr tmo_tick
        bcc @w
        lda #0
        rts
@brk:   lda #$FF
        sec
        rts
@got:   clc
        rts

; ============================================================================
; Receiving
; ============================================================================

; ---- take in what the modem sent, until the UART is empty or a packet's
; ring is full
pump:
@loop:  lda p_state
        cmp #PS_BODY
        bne @rd
        ldx p_slot
        bmi @rd
        lda rh,x
        sec
        sbc rt,x
        cmp #255
        beq @out                ; full: the reader goes first
@rd:    lda U_LSR
        lsr
        bcc @out
        lda U_DATA
        jsr pbyte
        bra @loop
@out:   rts

; ---- one byte from the modem
pbyte:
        ldx p_state
        cpx #PS_BODY
        beq @body
        cpx #PS_HDR
        beq @hdr
        cpx #PS_EOL
        bne @line
        jmp hdr_done            ; the CR after the header: the data follows

@line:  cmp #CR
        beq @end
        cmp #LF
        beq @end
        ldx lblen
        bne @add
        cmp #'['
        beq @hstart
@add:   cpx #LBMAX
        bcs @rts
        sta lbuf,x
        inc lblen
@rts:   rts
@end:   lda lblen
        beq @rts
        jsr line_done
        stz lblen
        rts

@hstart:
        lda #PS_HDR
        sta p_state
        stz p_nidx
        stz p_dig
        ldx #8
:       stz p_num,x
        dex
        bpl :-
        rts

@hdr:   cmp #']'
        beq @hend
        cmp #' '
        beq @sp
        sec
        sbc #'0'
        cmp #10
        bcs @rts
        ldx p_nidx              ; the number: 3 bytes at p_num + 3*index
        jsr num_digit
        lda #1
        sta p_dig
        rts
@sp:    lda p_dig
        beq @rts
        stz p_dig
        lda p_nidx
        cmp #2
        bcs @rts
        inc p_nidx
        rts
@hend:  lda #PS_EOL
        sta p_state
        rts

@body:  ldx p_slot
        bmi @cnt
        pha
        txa
        clc
        adc #>RINGS
        sta @st+2
        ldy rh,x
        pla
@st:    sta RINGS,y
        inc rh,x
@cnt:   lda p_cnt
        bne :++
        lda p_cnt+1
        bne :+
        dec p_cnt+2
:       dec p_cnt+1
:       dec p_cnt
        lda p_cnt
        ora p_cnt+1
        ora p_cnt+2
        bne @rts2
        jmp body_done
@rts2:  rts

; header number X (0-2) = number * 10 + A
num_digit:
        pha
        stx ps
        txa
        asl
        adc ps                  ; X*3
        tax
        asl p_num,x             ; n*2
        rol p_num+1,x
        rol p_num+2,x
        lda p_num,x
        sta ps
        lda p_num+1,x
        sta ps+1
        lda p_num+2,x
        sta ps+2
        asl p_num,x             ; n*8
        rol p_num+1,x
        rol p_num+2,x
        asl p_num,x
        rol p_num+1,x
        rol p_num+2,x
        clc                     ; n*8 + n*2
        lda p_num,x
        adc ps
        sta p_num,x
        lda p_num+1,x
        adc ps+1
        sta p_num+1,x
        lda p_num+2,x
        adc ps+2
        sta p_num+2,x
        pla                     ; + the digit
        clc
        adc p_num,x
        sta p_num,x
        bcc :+
        inc p_num+1,x
        bne :+
        inc p_num+2,x
:       rts

; the header is complete: where do the bytes go?
hdr_done:
        lda #PS_LINE
        sta p_state
        lda #$FF
        sta p_slot
        stz p_isg
        lda p_num
        ora p_num+1
        ora p_num+2
        bne @conn
        lda g_wait              ; id 0: the AT&G download
        beq @len
        lda g_slot
        sta p_slot
        lda #1
        sta p_isg
        lda #R_DATA
        sta r_code
        bra @len
@conn:  lda p_num
        sta pl
        lda p_num+1
        sta ph
        jsr find_id
        bcs @len
        stx p_slot
@len:   lda p_num+3
        sta p_cnt
        lda p_num+4
        sta p_cnt+1
        lda p_num+5
        sta p_cnt+2
        ora p_cnt+1
        ora p_cnt
        beq body_done
        lda #PS_BODY
        sta p_state
        rts

; the packet is complete
body_done:
        lda #PS_LINE
        sta p_state
        lda p_isg
        beq @rts
        stz p_isg               ; the download: the end of its data, and an OK
        stz g_wait              ; follows
        inc swallow
        ldx g_slot
        bmi @rts
        lda #ST_EOF
        sta z_st,x
        lda #$FF
        sta g_slot
@rts:   rts

; ---- socket X with the modem's connection pl/ph; C=1 if none
find_id:
        ldx #NSOCK-1
@s:     lda z_idl,x
        cmp pl
        bne @n
        lda z_idh,x
        cmp ph
        bne @n
        ora z_idl,x
        beq @n                  ; (0 is nobody)
        clc
        rts
@n:     dex
        bpl @s
        sec
        rts

; ---- a whole line from the modem
line_done:
        ldx #<s_rok
        ldy #>s_rok
        jsr lmatch
        bcc :+
        cpy lblen
        bne :+
        lda swallow             ; the end of a download
        beq @ok
        dec swallow
        rts
@ok:    lda #R_OK
        bra @code
:       lda lblen               ; "0" / "4": numeric results (before V1)
        cmp #1
        bne :++
        lda lbuf
        cmp #'0'
        beq @ok
        cmp #'4'
        bne :+
        lda #R_ERR
        bra @code
:       jmp @info
:       ldx #<s_rerr
        ldy #>s_rerr
        jsr lmatch
        bcc :+
        lda #R_ERR
        bra @code
:       ldx #<s_rnoans
        ldy #>s_rnoans
        jsr lmatch
        bcc :+
        lda #R_NOANS
@code:  sta r_code
        rts
:       ldx #<s_rnocar
        ldy #>s_rnocar
        jsr lmatch
        bcc :+
        jsr lnum                ; NO CARRIER n: n has ended
        jsr find_id
        bcs @rts
        lda #ST_EOF
        sta z_st,x
@rts:   rts
:       ldx #<s_rconn
        ldy #>s_rconn
        jsr lmatch
        bcc @info
        jsr lnum
        lda w_conn
        beq @incoming
        stz w_conn              ; the answer to ATC
        lda pl
        sta r_idl
        lda ph
        sta r_idh
        lda #R_CONN
        bra @code
@incoming:                      ; a caller: the socket waiting for one gets it
        ldx #NSOCK-1
:       lda z_lis,x
        bne @take
        dex
        bpl :-
        lda pl                  ; nobody waits: hang up on it
        sta kill_l
        lda ph
        sta kill_h
        rts
@take:  stz z_lis,x
        lda pl
        sta z_idl,x
        lda ph
        sta z_idh,x
        stz z_st,x
        lda #1
        sta kill_lis            ; and no more callers
        rts
@info:  ldx lblen               ; anything else: kept (ATI2's address)
        cpx #16
        bcc :+
        ldx #16
:       stx ilen
        dex
        bmi @r2
:       lda lbuf,x
        sta ibuf,x
        dex
        bpl :-
@r2:    rts

s_rok:    .byte "OK", 0
s_rerr:   .byte "ERROR", 0
s_rnoans: .byte "NO ANSWER", 0
s_rnocar: .byte "NO CARRIER", 0
s_rconn:  .byte "CONNECT", 0

; C=1 if the line starts with the string at X/Y; Y = its length
lmatch:
        stx @s+1
        sty @s+2
        ldy #0
@s:     lda $FFFF,y
        beq @yes
        cpy lblen
        bcs @no
        cmp lbuf,y
        bne @no
        iny
        bra @s
@yes:   sec
        rts
@no:    clc
        rts

; the number after the word at Y in the line -> pl/ph
lnum:
        stz pl
        stz ph
@n:     cpy lblen
        bcs @rts
        lda lbuf,y
        iny
        cmp #' '
        beq @n
        sec
        sbc #'0'
        cmp #10
        bcs @rts
        pha                     ; pl/ph = pl/ph * 10 + digit
        lda pl
        sta ps
        lda ph
        sta ps+1
        asl pl
        rol ph
        asl pl
        rol ph
        clc
        lda pl
        adc ps
        sta pl
        lda ph
        adc ps+1
        sta ph
        asl pl
        rol ph
        pla
        clc
        adc pl
        sta pl
        bcc @n
        inc ph
        bra @n
@rts:   rts

; ---- what the parser left to do, outside of a command: stop listening
; once a caller came, hang up on callers nobody waits for
pending:
        lda g_wait              ; not while a download comes: its data is
        bne @rts                ; ahead of any answer
        lda kill_lis
        beq :+
        stz kill_lis
        lda #<at_n0
        ldx #>at_n0
        jsr at_str
        jsr at_wait5
:       lda kill_l
        ora kill_h
        beq @rts
        lda kill_l
        sta dl
        lda kill_h
        sta dh
        stz kill_l
        stz kill_h
        jsr at_begin
        lda #'H'
        jsr u_putc
        jsr u_dec
        jsr u_cr
        jsr at_wait5
@rts:   rts

at_wait5:
        lda #<300
        ldx #>300
        jmp at_wait

at_n0:  .byte "N0", 0

; ============================================================================
; The socket interface NETDRV's hooks use
; ============================================================================

; ---- data available on socket X: Z=0 if some.  A = its state.
rx_avail:
        phx
        lda txlen
        beq :+
        jsr sock_flush
:       lda z_ok
        beq :+
        jsr pending
        jsr pump
:       plx
        lda rh,x
        sec
        sbc rt,x
        sta tmp
        stz tmp2
        lda z_st,x
        ldy tmp
        rts

; ---- one byte from socket X's ring (some must be there) -> A
rx_byte:
        txa
        clc
        adc #>RINGS
        sta @ld+2
        ldy rt,x
@ld:    lda RINGS,y
        inc rt,x
        rts

; ---- socket X: send A.  Collected, and sent as one ATT when CHROUT is done
; (CLRCHN), the buffer is full, or another socket is written to.
sock_put:
        sta outc
        lda f_dead,x
        bne @rts
        lda txlen
        beq @set
        cpx tx_slot
        beq @add
        phx
        jsr sock_flush
        plx
@set:   stx tx_slot
@add:   ldy txlen
        lda outc
        sta txbuf,y
        iny
        sty txlen
        cpy #TXMAX
        bcc @rts
        phx
        jsr sock_flush
        plx
@rts:   rts

; ---- what is collected goes to the modem: ATCn (if n is not current),
; ATT<count> and the bytes
sock_flush:
        lda txlen
        jeq @rts
        lda z_ok
        jeq @drop
        ldx tx_slot
        lda f_dead,x
        jne @drop
@w:     lda z_idl,x             ; a listener's caller not here yet: wait
        ora z_idh,x
        bne @conn
        lda z_lis,x
        jeq @drop
        jsr pump
        jsr STOP
        beq @stop
        ldx tx_slot
        bra @w
@conn:  lda z_st,x
        bne @drop               ; closed by the peer
        lda z_idl,x
        sta dl
        cmp zcurl
        bne @sel
        lda z_idh,x
        sta dh
        cmp zcurh
        beq @send
@sel:   lda z_idh,x
        sta dh
        jsr at_begin
        lda #'C'
        jsr u_putc
        jsr u_dec
        jsr u_cr
        jsr at_wait20
        bcs @drop
        cmp #R_OK
        bne @drop
        ldx tx_slot
        lda z_idl,x
        sta zcurl
        lda z_idh,x
        sta zcurh
@send:  jsr at_begin
        lda #'T'
        jsr u_putc
        lda txlen
        sta dl
        stz dh
        jsr u_dec
        jsr u_cr
        ldx #0
:       lda txbuf,x
        jsr u_putc
        inx
        cpx txlen
        bne :-
        jsr at_wait20
        bra @drop
@stop:  lda #2
        jsr set_st
@drop:  stz txlen
@rts:   rts

; ---- a command: A = command (C_*), X = socket, payload in cbuf/cblen.
; Returns A = result, C=1 if not 0; the message goes to channel 15.
issue:
        sta za
        stx zs
        lda z_ok
        bne @up
        jsr z_init              ; perhaps it is there now
        bcc @up
        lda #<m_nomodem
        ldx #>m_nomodem
        ldy #69
        jmp fail
@up:    jsr pending
        lda za
        asl
        tax
        jmp (itab-2,x)

itab:   .word i_connect, i_listen, i_httpget, i_close, i_resolve, i_status, i_ping, i_reset

m_nomodem: .byte "69,NO MODEM", 0
m_refused: .byte "63,NO ANSWER", 0
m_unreach: .byte "65,NETWORK UNREACHABLE", 0
m_inuse:   .byte "67,ADDRESS IN USE", 0
m_dlfail:  .byte "66,DOWNLOAD FAILED", 0
m_noreply: .byte "62,NO REPLY", 0
m_nores:   .byte "30,NOT SUPPORTED", 0
m_okc:     .byte "00,OK,", 0
m_ms:      .byte " MS", 0
m_zim:     .byte ",ZIMODEM", 0
s_ip0:     .byte "0.0.0.0", 0

; the message at A/X, result Y: C=1
fail:   phy
        jsr set_msg
        pla
        sec
        rts

ok_msg: lda #<m_ok
        ldx #>m_ok
        jsr set_msg
        lda #0
        clc
        rts

; at_wait gave C=1: A = 0 time up, $FF STOP
wait_fail:
        cmp #0
        beq @tmo
        lda #2
        jsr set_st
        lda #<m_break
        ldx #>m_break
        ldy #64
        bra fail
@tmo:   lda #<m_timeout
        ldx #>m_timeout
        ldy #64
        bra fail

; the answer was ERROR or NO ANSWER: A = r_code
other_fail:
        cmp #R_NOANS
        bne :+
        lda #<m_refused
        ldx #>m_refused
        ldy #63
        bra fail
:       lda #<m_unreach
        ldx #>m_unreach
        ldy #65
        bra fail

; ---- TCP:host:port -> ATC"host:port"
i_connect:
        lda #1
        sta w_conn
        jsr at_begin
        lda #'C'
        jsr u_putc
        lda #'"'
        jsr u_putc
        ldy #0
        jsr u_cbuf
        lda #'"'
        jsr u_putc
        jsr u_cr
        lda #<1800
        ldx #>1800
        jsr at_wait
        stz w_conn
        bcs wait_fail
        cmp #R_CONN
        bne other_fail
        ldx zs
        lda r_idl
        sta z_idl,x
        sta zcurl
        lda r_idh
        sta z_idh,x
        sta zcurh
        stz z_st,x
        jmp ok_msg

; ---- TCP::port -> ATA<port>; the caller is assigned when CONNECT n comes
i_listen:
        ldx #NSOCK-1            ; one waiting socket at a time: CONNECT n
:       lda z_lis,x             ; does not say which port was called
        bne @inuse
        dex
        bpl :-
        jsr at_begin
        lda #'A'
        jsr u_putc
        ldy #1                  ; after the ':'
        jsr u_cbuf
        jsr u_cr
        jsr at_wait20
        jcs wait_fail
        cmp #R_OK
        jne other_fail
        ldx zs
        lda #1
        sta z_lis,x
        jmp ok_msg
@inuse: lda #<m_inuse
        ldx #>m_inuse
        ldy #67
        jmp fail

; ---- HTTP(S)://... -> AT&G"url": the modem fetches it, then sends it as one
; packet with id 0
i_httpget:
        lda zs
        sta g_slot
        lda #1
        sta g_wait
        jsr at_begin
        lda #'&'
        jsr u_putc
        lda #'G'
        jsr u_putc
        lda #'"'
        jsr u_putc
        ldy #0
        jsr u_cbuf
        lda #'"'
        jsr u_putc
        jsr u_cr
        lda #<3600              ; the modem fetches it all first
        ldx #>3600
        jsr at_wait
        bcs @tmo
        cmp #R_DATA
        bne @fail
        jmp ok_msg
@tmo:   ldx #$FF                ; whatever comes later goes nowhere
        stx g_slot
        jmp wait_fail
@fail:  stz g_wait
        lda #$FF
        sta g_slot
        lda #<m_dlfail
        ldx #>m_dlfail
        ldy #66
        jmp fail

; ---- CLOSE: ATH<id>, or ATN0 for a socket still waiting for a caller
i_close:
        ldx zs
        cpx tx_slot
        bne :+
        jsr sock_flush
:       ldx zs
        cpx g_slot              ; a download still coming goes nowhere
        bne :+
        lda #$FF
        sta g_slot
:       cpx p_slot
        bne :+
        lda #$FF
        sta p_slot
:       lda z_lis,x
        beq :+
        stz z_lis,x
        lda #<at_n0
        ldx #>at_n0
        jsr at_str
        jsr at_wait5
:       ldx zs
        lda z_idl,x
        sta dl
        lda z_idh,x
        sta dh
        ora dl
        beq @done
        jsr at_begin
        lda #'H'
        jsr u_putc
        jsr u_dec
        jsr u_cr
        jsr at_wait5
        stz zcurl               ; the modem picks another current one
        stz zcurh
@done:  ldx zs
        jsr slot_reset
        jmp ok_msg

; ---- RESOLVE: Zimodem has no command for it
i_resolve:
        lda #<m_nores
        ldx #>m_nores
        ldy #30
        jmp fail

; ---- STATUS -> ATI2 (the address): 00,OK,<address>,ZIMODEM
i_status:
        stz ilen
        lda #<at_i2
        ldx #>at_i2
        jsr at_str
        jsr at_wait20
        jcs wait_fail
        cmp #R_OK
        jne other_fail
        ; 0.0.0.0 (or nothing): not on a WiFi network
        lda ilen
        beq @nowifi
        cmp #7
        bne @ok
        ldy #6
:       lda ibuf,y
        cmp s_ip0,y
        bne @ok
        dey
        bpl :-
@nowifi:
        lda #<m_unreach
        ldx #>m_unreach
        ldy #65
        jmp fail
@ok:    lda #<m_okc
        ldx #>m_okc
        jsr set_msg
        ldx #0
:       cpx ilen
        beq :+
        lda ibuf,x
        jsr msg_add
        inx
        bra :-
:       lda #<m_zim
        ldx #>m_zim
        jsr msg_adds
        lda #0
        clc
        rts

at_i2:  .byte "I2", 0

; ---- PING host -> AT+PING"host", timed: 00,OK,<n> MS
i_ping:
        jsr RDTIM
        sta zt
        jsr at_begin
        lda #'+'
        jsr u_putc
        lda #<s_ping
        ldx #>s_ping
        jsr u_puts
        ldy #0
        jsr u_cbuf
        lda #'"'
        jsr u_putc
        jsr u_cr
        jsr at_wait20
        jcs wait_fail
        cmp #R_OK
        beq :+
        lda #<m_noreply
        ldx #>m_noreply
        ldy #62
        jmp fail
:       jsr RDTIM               ; jiffies * 50/3 ~ * 17 = milliseconds
        sec
        sbc zt
        sta dl
        stz dh
        ldx #4
:       asl dl
        rol dh
        dex
        bne :-
        clc
        adc dl
        sta dl
        bcc :+
        inc dh
:       lda #<m_okc
        ldx #>m_okc
        jsr set_msg
        jsr dec_digits
:       dex
        bmi :+
        lda dd,x
        phx
        jsr msg_add
        plx
        bra :-
:       lda #<m_ms
        ldx #>m_ms
        jsr msg_adds
        lda #0
        clc
        rts

s_ping: .byte "PING", $22, 0

; ---- RESET: hang up everything, stop listening, forget it all
i_reset:
        lda #<at_hn0
        ldx #>at_hn0
        jsr at_str
        jsr at_wait20
        php
        pha
        jsr z_forget
        pla
        plp
        jcs wait_fail
        cmp #R_OK
        jne other_fail
        jmp ok_msg

at_hn0: .byte "HN0", 0

; the zero-terminated string at A/X to the modem (no CR)
u_puts:
        sta @s+1
        stx @s+2
        ldy #0
@s:     lda $FFFF,y
        beq @rts
        jsr u_putc
        iny
        bra @s
@rts:   rts

; ---- the message: add A / the zero-terminated string at A/X
msg_add:
        ldy msglen
        cpy #60
        bcs :+
        sta msg,y
        inc msglen
:       rts

msg_adds:
        sta @s+1
        stx @s+2
        ldx #0
@s:     lda $FFFF,x
        beq @rts
        jsr msg_add
        inx
        bra @s
@rts:   rts
