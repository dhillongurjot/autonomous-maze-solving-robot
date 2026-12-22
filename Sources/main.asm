;*******************************************************************
;* COE538 Final Project - Robot Guidance Challenge                  *
;*                                                                 *
;* Gurjot Dhillon, Harshan Singh and Rayyan Irfan                   *
;*                                                                 *
;* EEbot follows the line, handles junctions and dead ends,        *
;* remembers the route, and returns after reaching the end.        *
;*******************************************************************
; export symbols
            XDEF Entry, _Startup            ; export 'Entry' symbol
            ABSENTRY Entry                  ; for absolute assembly: mark this as application entry point
; Include derivative-specific definitions
        INCLUDE 'derivative.inc'

;***************************************************************
*  TUNING BLOCK                                                   *
*  Every value that depends on the robot or the test is set here. *
;***************************************************************
; Test mode
; around, rear bumper = stop
; 2 = full maze program
TEST_MODE    EQU   2

; is over tape (darker surface = higher reading).
THRESH_A     EQU   $60                       ; A, front
THRESH_B     EQU   $A0                       ; B, left
THRESH_C     EQU   $40                       ; C, middle
THRESH_D     EQU   $A0                       ; D, right

USE_EF       EQU   0

; reading may move on each side before the robot steers.
EF_CENTRE    EQU   $46
EF_BAND_HI   EQU   $20                       ; steer left above EF_CENTRE + this
EF_BAND_LO   EQU   $0C                       ; steer right below EF_CENTRE - this
EF_HI        EQU   EF_CENTRE+EF_BAND_HI
EF_LO        EQU   EF_CENTRE-EF_BAND_LO

; Times, in timer ticks (23 ticks = 1 second)
T_JFWD       EQU   8                         ; drive past a junction before pivoting
T_TURN_90    EQU   22                        ; 90 degree pivot
T_SPIN_180   EQU   52                        ; 180 degree pivot
T_BACKUP     EQU   12                        ; reverse away from a dead-end block
T_LOST       EQU   46                        ; time off the line before stopping

SETTLE       EQU   200

MAX_JUNC     EQU   8                         ; maximum junctions the maze memory can hold

;***************************************************************
*  Fixed definitions                                              *
;***************************************************************
LCD_DAT      EQU   PORTB                     ; LCD data port, bits PB7-PB0
LCD_CNTR     EQU   PTJ                       ; LCD control port, bits PJ7 (E), PJ6 (RS)
LCD_E        EQU   $80                       ; LCD E-signal pin
LCD_RS       EQU   $40                       ; LCD RS-signal pin

; States
IDLE         EQU   0                         ; stopped, waiting for the front bumper
WAIT_REL     EQU   1                         ; waiting for the front bumper to be released
FOLLOW       EQU   2                         ; following the line
JUNC_FWD     EQU   3                         ; driving past a junction before a turn
ROTATE       EQU   4                         ; pivoting at a junction or turning around
BACKUP       EQU   5                         ; reversing away from a dead end
DONE         EQU   6                         ; finished
LOST         EQU   7                         ; error, stopped

; Bits in SENSOR_DARK (1 = that sensor is over tape)
DARK_A       EQU   %00000001
DARK_B       EQU   %00000010
DARK_C       EQU   %00000100
DARK_D       EQU   %00001000
DARK_AC      EQU   %00000101                 ; A and C: line ahead of the robot
DARK_BD      EQU   %00001010                 ; B and D: line to either side

OPT_L        EQU   %00000001                 ; left
OPT_S        EQU   %00000010                 ; straight
OPT_R        EQU   %00000100                 ; right
OPT_FIXED    EQU   %10000000                 ; set in OPTS once a junction's choice has been corrected

; Variables
;***************************************************************
             ORG   $3850
TOF_COUNTER  dc.b  0                         ; timer, incremented at 23 Hz by TOF_ISR
CRNT_STATE   dc.b  0                         ; current state
T_ALARM      ds.b  1                         ; end time for the timed states
T_LOST_AT    ds.b  1                         ; end time for "off the line too long"

SENSOR_LINE  ds.b  1                         ; 0: E-F line sensor
SENSOR_BOW   ds.b  1                         ; 1: A, front
SENSOR_PORT  ds.b  1                         ; 2: B, left
SENSOR_MID   ds.b  1                         ; 3: C, middle
SENSOR_STBD  ds.b  1                         ; 4: D, right
SENSOR_NUM   ds.b  1                         ; sensor currently selected
TEMP         ds.b  1                         ; scratch byte for SELECT_SENSOR
SENSOR_DARK  ds.b  1                         ; DARK_x bits set by CLASSIFY

; Driving
ROT_DIR      ds.b  1                         ; pivot direction: 0 = left, 1 = right
LAST_STEER   ds.b  1                         ; last steering direction: 0 = left, 1 = right
OFFLINE      ds.b  1                         ; 1 = no sensor sees the line
JUNC_ARMED   ds.b  1                         ; 1 = junction detection enabled

; Maze memory
JUNC_NUM     ds.b  1                         ; number of junctions recorded
PATH         ds.b  MAX_JUNC                  ; PATH[n] = choice taken at junction n
OPTS         ds.b  MAX_JUNC                  ; OPTS[n] = options available at junction n
JUNC_OPTS    ds.b  1                         ; options seen at the current junction
RETRY        ds.b  1                         ; 1 = returning to correct the last junction
RETURNING    ds.b  1                         ; 1 = on the return trip to the start
RET_IDX      ds.b  1                         ; return trip: next junction to reverse
LAST_CHOICE  ds.b  1                         ; last turn taken (for the display)

; Battery voltage digits
TEN_THOUS    ds.b  1                         ; 10,000 digit
THOUSANDS    ds.b  1                         ; 1,000 digit
HUNDREDS     ds.b  1                         ; 100 digit
TENS         ds.b  1                         ; 10 digit
UNITS        ds.b  1                         ; 1 digit
BCD_SPARE    ds.b  2                         ; cleared by int2BCD
NO_BLANK     ds.b  1                         ; leading-zero blanking flag for BCD2ASC

; Main program
;***************************************************************
             ORG   $4000                     ; Where the code starts
Entry:
_Startup:
             LDS   #$4000                    ; initialize the stack pointer

             BSET  DDRA,%00111111            ; PA0,1 motor dir. + PA2-4 sensor select + PA5 LED enable
             BCLR  PTT,%00110000             ; motors off before the pins become outputs
             BSET  DDRT,%01110000            ; PT4,5 motors + PT6 ALIVE LED

             MOVB  #IDLE,CRNT_STATE          ; start in IDLE (stopped)
             JSR   INIT_RUN                  ; empty maze memory

             JSR   initAD                    ; initialize the A/D converter (bumpers, guider, battery)
             JSR   initLCD                   ; initialize the LCD
             JSR   clrLCD                    ; clear the LCD and home the cursor

             LDX   #msgTop                   ; print the fixed line 1 labels once
             JSR   putsLCD
             LDAA  #$C0                      ; move the cursor to line 2
             JSR   cmd2LCD
             LDX   #msgBot                   ; line 2 labels: maze information
             LDAA  #TEST_MODE
             BNE   ST_LABELS
             LDX   #msgCal                   ; MODE 0: sensor labels instead
ST_LABELS    JSR   putsLCD

             JSR   ENABLE_TOF                ; start the 23 Hz timer overflow interrupt
             CLI                             ; enable interrupts

MAIN         LDAA  PTT                       ; toggle the ALIVE LED (PT6) every pass;
             EORA  #%01000000                ; it stops blinking if the program hangs
             STAA  PTT
             JSR   G_LEDS_ON                 ; read the guider sensors with the LEDs on
             JSR   READ_SENSORS
             JSR   G_LEDS_OFF
             JSR   CLASSIFY                  ; convert readings to tape/floor bits
             JSR   UPDT_DISPL                ; refresh the LCD
             LDAA  CRNT_STATE                ; pass the current state to the dispatcher
             JSR   DISPATCHER                ; run the current state's routine once
             BRA   MAIN

; Display text
;***************************************************************
; 01234567890123456789          LCD column numbers
msgTop       dc.b  "          Batt     V",0  ; state at 0-6, battery volts at 15-18
msgBot       dc.b  "Jct   Turn",0            ; junctions at 4, last turn at 11, what it's doing at 13-19
msgCal       dc.b  "A   B   C   D   E",0     ; MODE 0: sensor values at 1, 5, 9, 13, 17
modetab      dc.b  "EXPLORE",0               ; heading into the maze
             dc.b  "RETRY  ",0               ; returning to correct a dead-end choice
             dc.b  "RETURN ",0               ; return trip to the start
tab          dc.b  "IDLE   ",0
             dc.b  "WAITREL",0
             dc.b  "FOLLOW ",0
             dc.b  "JUNCFWD",0
             dc.b  "ROTATE ",0
             dc.b  "BACKUP ",0
             dc.b  "DONE   ",0
             dc.b  "LOST   ",0

; Subroutines
;***************************************************************
*  State Dispatcher                                               *
*  Input: current state in ACCA                                   *
;***************************************************************
DISPATCHER   CMPA  #IDLE                     ; IDLE state?
             BNE   NOT_IDLE                  ; no: check the next state
             JSR   IDLE_ST                   ; yes: run its routine once
             BRA   DISP_EXIT                 ; and exit

NOT_IDLE     CMPA  #WAIT_REL
             BNE   NOT_WAIT
             JSR   WAIT_REL_ST
             BRA   DISP_EXIT

NOT_WAIT     CMPA  #FOLLOW
             BNE   NOT_FOLLOW
             JSR   FOLLOW_ST
             BRA   DISP_EXIT

NOT_FOLLOW   CMPA  #JUNC_FWD
             BNE   NOT_JFWD
             JSR   JUNC_FWD_ST
             BRA   DISP_EXIT

NOT_JFWD     CMPA  #ROTATE
             BNE   NOT_ROTATE
             JSR   ROTATE_ST
             BRA   DISP_EXIT

NOT_ROTATE   CMPA  #BACKUP
             BNE   NOT_BACKUP
             JSR   BACKUP_ST
             BRA   DISP_EXIT

NOT_BACKUP   CMPA  #DONE
             BNE   NOT_DONE
             JSR   STOPPED_ST                ; DONE and LOST behave the same
             BRA   DISP_EXIT

NOT_DONE     CMPA  #LOST
             BNE   NOT_LOST
             JSR   STOPPED_ST
             BRA   DISP_EXIT

NOT_LOST     SWI                             ; undefined state: stop and return to the monitor
DISP_EXIT    RTS                             ; single exit point

;***************************************************************
*  IDLE: motors off. Front bumper pressed -> WAIT_REL.            *
*  In TEST_MODE 0 the robot stays in IDLE (display only).         *
;***************************************************************
IDLE_ST      LDAA  #TEST_MODE                ; TEST_MODE 0: never start
             BEQ   ID_EXIT
             BRSET PORTAD0,$04,ID_EXIT       ; front bumper not pressed: stay
             MOVB  #WAIT_REL,CRNT_STATE      ; pressed: wait for release
ID_EXIT      RTS

;***************************************************************
*  WAIT_REL: start the run once the front bumper is released      *
;***************************************************************
WAIT_REL_ST  BRCLR PORTAD0,$04,WR_EXIT       ; still pressed: stay
             JSR   INIT_RUN                  ; clear the maze memory
             JSR   INIT_FOLLOW               ; motors forward
             MOVB  #FOLLOW,CRNT_STATE
WR_EXIT      RTS

;***************************************************************
*  FOLLOW: the main driving state. Three checks in priority order:*
*    1. bumpers (dead end / destination)                          *
*    2. junctions                                                 *
*    3. steering along the line                                   *
*  Each helper returns ACCA = 1 if it changed the state, in which *
*  case the remaining checks are skipped for this pass.           *
;***************************************************************
FOLLOW_ST    JSR   FOL_BUMPERS
             TSTA
             BNE   FOL_EXIT
             JSR   FOL_JUNCTION
             TSTA
             BNE   FOL_EXIT
             JSR   FOL_STEER
FOL_EXIT     RTS

;***************************************************************
*  FOL_BUMPERS                                                    *
*  Front bumper = dead end:                                       *
*    TEST_MODE 1: turn around.                                    *
*    TEST_MODE 2: the last junction choice was wrong. Turn around *
*      and set RETRY so that junction is corrected on arrival.    *
*      Stop (LOST) if a correction is impossible: no junction     *
*      recorded, already retrying, junction already corrected,    *
*      or on the return trip.                                     *
*  Rear bumper = destination:                                     *
*    TEST_MODE 1, or already returning: stop (DONE).              *
*    TEST_MODE 2: turn around and start the return trip.          *
*  Returns: ACCA = 1 if the state changed, else 0                 *
;***************************************************************
FOL_BUMPERS  BRSET PORTAD0,$04,FB_NO_FRONT   ; front not pressed -> check rear
             LDAA  #TEST_MODE
             CMPA  #2
             BLO   FB_TURN_AROUND            ; TEST_MODE 1: just turn around
             TST   RETURNING
             BNE   FB_FAIL                   ; return trip shouldn't hit anything
             TST   RETRY
             BNE   FB_FAIL                   ; a second dead end before fixing the first
             LDAB  JUNC_NUM
             BEQ   FB_FAIL                   ; dead end before any junction
             DECB                            ; B = index of the last junction
             LDX   #OPTS
             ABX
             LDAA  0,X
             BITA  #OPT_FIXED
             BNE   FB_FAIL                   ; both branches of that junction dead-ended
             MOVB  #1,RETRY                  ; go back and fix the last junction
FB_TURN_AROUND JSR INIT_BACKUP
             MOVB  #BACKUP,CRNT_STATE
             BRA   FB_CHANGED

FB_FAIL      JSR   MOT_OFF
             MOVB  #LOST,CRNT_STATE
             BRA   FB_CHANGED

FB_NO_FRONT  BRSET PORTAD0,$08,FB_NONE       ; rear not pressed -> nothing to do
             LDAA  #TEST_MODE
             CMPA  #2
             BLO   FB_DONE                   ; TEST_MODE 1: rear bumper = stop
             TST   RETURNING
             BNE   FB_DONE                   ; tapped again on the way back = stop
             MOVB  #1,RETURNING              ; destination reached: start the return trip
             MOVB  JUNC_NUM,RET_IDX          ; undo the junctions from the last one down
             MOVB  #1,ROT_DIR                ; turn around (pivot right)
             LDAA  #T_SPIN_180
             JSR   INIT_ROTATE
             MOVB  #ROTATE,CRNT_STATE
             BRA   FB_CHANGED

FB_DONE      JSR   MOT_OFF
             MOVB  #DONE,CRNT_STATE
FB_CHANGED   LDAA  #1
             BRA   FB_EXIT
FB_NONE      CLRA
FB_EXIT      RTS

;***************************************************************
*  FOL_JUNCTION (TEST_MODE 2 only)                                *
*  A junction is detected when B or D sees tape while C is still  *
*  on the line. Detection is then disabled (JUNC_ARMED = 0) until *
*  B and D are both back over the floor, so one junction is never *
*  counted twice.                                                 *
*  1 option  (a corner): take it, nothing recorded.               *
*  2 options (a choice): DECIDE picks the turn.                   *
*  Returns: ACCA = 1 if the state changed, else 0                 *
;***************************************************************
FOL_JUNCTION LDAA  #TEST_MODE
             CMPA  #2
             BLO   FJ_NONE                   ; junctions only in TEST_MODE 2
             TST   JUNC_ARMED
             BNE   FJ_ARMED
             LDAA  SENSOR_DARK               ; not armed: re-arm once B and D
             ANDA  #DARK_BD                  ; are both over the floor
             BNE   FJ_NONE
             MOVB  #1,JUNC_ARMED
             BRA   FJ_NONE

FJ_ARMED     LDAA  SENSOR_DARK
             ANDA  #DARK_BD
             BEQ   FJ_NONE                   ; B and D both light: no junction
             BRCLR SENSOR_DARK,DARK_C,FJ_NONE ; C off the tape: drifting, not a junction
             CLR   JUNC_ARMED                ; junction found: disable detection until it is passed
             JSR   GET_OPTIONS               ; ACCA = which ways are possible
             STAA  JUNC_OPTS
             CMPA  #OPT_L                    ; only one way = a corner
             BEQ   FJ_EXEC
             CMPA  #OPT_R
             BEQ   FJ_EXEC
             CMPA  #OPT_S
             BEQ   FJ_NONE
             JSR   DECIDE                    ; two ways: decide (ACCA = turn)
             CMPA  #$FF
             BEQ   FJ_FAIL                   ; DECIDE found a problem
FJ_EXEC      JSR   EXEC_TURN                 ; ACCA = 1 if it started a turn
             BRA   FJ_EXIT

FJ_FAIL      JSR   MOT_OFF
             MOVB  #LOST,CRNT_STATE
             LDAA  #1
             BRA   FJ_EXIT
FJ_NONE      CLRA
FJ_EXIT      RTS

;***************************************************************
*  GET_OPTIONS: which directions are possible at this junction    *
*    B on tape = left branch, A on tape = line continues straight,*
*    D on tape = right branch                                     *
*  Returns: ACCA = OPT_L/OPT_S/OPT_R bits combined                *
;***************************************************************
GET_OPTIONS  CLRB
             BRCLR SENSOR_DARK,DARK_B,GO_NO_L
             ORAB  #OPT_L
GO_NO_L      BRCLR SENSOR_DARK,DARK_A,GO_NO_S
             ORAB  #OPT_S
GO_NO_S      BRCLR SENSOR_DARK,DARK_D,GO_NO_R
             ORAB  #OPT_R
GO_NO_R      TBA
             RTS

;***************************************************************
*  DECIDE: choose the turn at a two-way junction.                 *
*  Passed: JUNC_OPTS   Returns: ACCA = turn, or $FF = error       *
*    Return trip:  take the next recorded choice in reverse order,*
*                  mirrored (left <-> right, straight unchanged). *
*    Retrying:     arriving back from a dead end. Change the last *
*                  junction's choice to its other option, mark it *
*                  corrected, and work out the turn from here.    *
*    New junction: take the first available option (left, then   *
*                  straight, then right) and record it.           *
;***************************************************************
DECIDE       TST   RETURNING
             BNE   DC_RETURN
             TST   RETRY
             BNE   DC_RETRY

             LDAA  JUNC_NUM                  ; new junction
             CMPA  #MAX_JUNC
             BHS   DC_FAIL                   ; memory full
             LDAA  JUNC_OPTS
             JSR   PICK_FIRST                ; ACCA = choice
             LDX   #PATH                     ; PATH[JUNC_NUM] = choice
             LDAB  JUNC_NUM
             ABX
             STAA  0,X
             LDX   #OPTS                     ; OPTS[JUNC_NUM] = options
             ABX
             LDAB  JUNC_OPTS
             STAB  0,X
             INC   JUNC_NUM                  ; one more junction recorded
             BRA   DC_EXIT                   ; turn = choice (still in ACCA)

DC_RETRY     LDAB  JUNC_NUM                  ; B = index of the last junction
             DECB
             LDX   #OPTS
             ABX
             LDAA  0,X
             ANDA  #%00000111                ; its options, without the FIXED bit
             PSHX                            ; save the OPTS pointer
             LDX   #PATH
             ABX
             EORA  0,X                       ; ACCA = the option not taken last time
             LDAB  0,X                       ; ACCB = the option taken last time
             STAA  0,X                       ; record the corrected choice
             PULX                            ; X = OPTS pointer again
             PSHA
             LDAA  0,X                       ; mark this junction as corrected
             ORAA  #OPT_FIXED
             STAA  0,X
             PULA
             EXG   A,B                       ; A = taken, B = other
             JSR   RETRY_TURN                ; ACCA = turn to make from here
             CLR   RETRY                     ; correction done
             BRA   DC_EXIT

DC_RETURN    LDAB  RET_IDX
             BEQ   DC_FAIL                   ; more junctions than were recorded
             DECB
             STAB  RET_IDX
             LDX   #PATH
             ABX
             LDAA  0,X                       ; the choice made on the way in
             JSR   SWAP_LR                   ; mirror it for the way back
             BRA   DC_EXIT

DC_FAIL      LDAA  #$FF
DC_EXIT      RTS

;***************************************************************
*  PICK_FIRST: ACCA = options -> ACCA = left if possible, else    *
*  straight, else right                                           *
;***************************************************************
PICK_FIRST   BITA  #OPT_L
             BEQ   PF_NOT_L
             LDAA  #OPT_L
             BRA   PF_EXIT
PF_NOT_L     BITA  #OPT_S
             BEQ   PF_NOT_S
             LDAA  #OPT_S
             BRA   PF_EXIT
PF_NOT_S     LDAA  #OPT_R
PF_EXIT      RTS

;***************************************************************
*  RETRY_TURN: on arriving back at a junction from the wrong      *
*  branch, find the turn that leads onto the other branch.        *
*  Passed: ACCA = branch taken, ACCB = other branch               *
*  Returns: ACCA = turn                                           *
*    took straight     -> the other branch, mirrored              *
*    other is straight -> the same turn as before                 *
*    left and right    -> straight across                         *
;***************************************************************
RETRY_TURN   CMPA  #OPT_S
             BNE   RT_X_NOT_S
             TBA                             ; took straight: mirror the other branch
             JSR   SWAP_LR
             BRA   RT_EXIT
RT_X_NOT_S   CMPB  #OPT_S
             BEQ   RT_EXIT                   ; other is straight: same turn as before (in A)
             LDAA  #OPT_S                    ; left/right: straight across
RT_EXIT      RTS

;***************************************************************
*  SWAP_LR: ACCA left <-> right, straight unchanged               *
;***************************************************************
SWAP_LR      CMPA  #OPT_L
             BNE   SW_NOT_L
             LDAA  #OPT_R
             BRA   SW_EXIT
SW_NOT_L     CMPA  #OPT_R
             BNE   SW_EXIT
             LDAA  #OPT_L
SW_EXIT      RTS

;***************************************************************
*  EXEC_TURN: carry out the turn in ACCA                          *
*  Straight: keep following (returns 0)                           *
*  Left or right: drive past the junction, then pivot (returns 1) *
;***************************************************************
EXEC_TURN    STAA  LAST_CHOICE
             CMPA  #OPT_S
             BEQ   ET_STRAIGHT
             CMPA  #OPT_L
             BNE   ET_RIGHT
             CLR   ROT_DIR                   ; left
             BRA   ET_GO
ET_RIGHT     MOVB  #1,ROT_DIR                ; right
ET_GO        JSR   INIT_JFWD
             MOVB  #JUNC_FWD,CRNT_STATE
             LDAA  #1
             BRA   ET_EXIT
ET_STRAIGHT  CLRA
ET_EXIT      RTS

;***************************************************************
*  FOL_STEER: keep the robot on the line.                         *
*   C on tape        -> centred: drive straight (or fine-steer   *
*                       with E-F if USE_EF = 1)                   *
*   C off, D on tape -> line is to the right: pivot right         *
*   C off, B on tape -> line is to the left: pivot left           *
*   C off, A on tape -> nearly centred: drive straight            *
*   no tape          -> keep turning the last steering direction; *
*                       stop after T_LOST. On the return trip     *
*                       this means the start has been reached.    *
;***************************************************************
FOL_STEER    BRSET SENSOR_DARK,DARK_C,FS_CENTRED ; C on tape: centred
             BRCLR SENSOR_DARK,DARK_D,FS_NOT_D   ; line under the right sensor?
             JSR   PIVOT_RIGHT               ; yes: turn back towards it
             MOVB  #1,LAST_STEER
             BRA   FS_FOUND
FS_NOT_D     BRCLR SENSOR_DARK,DARK_B,FS_NOT_B   ; line under the left sensor?
             JSR   PIVOT_LEFT                ; yes: turn back towards it
             CLR   LAST_STEER
             BRA   FS_FOUND
FS_NOT_B     BRCLR SENSOR_DARK,DARK_A,FS_OFF     ; only A on tape: still close
             JSR   MOT_FWD
FS_FOUND     CLR   OFFLINE
             BRA   FS_EXIT

FS_OFF       TST   OFFLINE                   ; nothing on tape
             BNE   FS_CHK_LOST
             MOVB  #1,OFFLINE                ; just left the line: start the lost timer
             LDAA  TOF_COUNTER
             ADDA  #T_LOST
             STAA  T_LOST_AT
             BRA   FS_SEARCH
FS_CHK_LOST  LDAA  TOF_COUNTER               ; off the line for T_LOST yet?
             SUBA  T_LOST_AT
             BMI   FS_SEARCH                 ; not yet: keep searching
             JSR   MOT_OFF
             TST   RETURNING
             BEQ   FS_LOST
             MOVB  #DONE,CRNT_STATE          ; end of the line on the return trip: home
             BRA   FS_EXIT
FS_LOST      MOVB  #LOST,CRNT_STATE
             BRA   FS_EXIT
FS_SEARCH    TST   LAST_STEER                ; keep turning in the last steering direction
             BNE   FS_SEARCH_R
             JSR   VEER_LEFT
             BRA   FS_EXIT
FS_SEARCH_R  JSR   VEER_RIGHT
             BRA   FS_EXIT

FS_CENTRED   CLR   OFFLINE
             LDAA  #USE_EF                   ; E-F fine steering enabled?
             BNE   FS_USE_EF
             JSR   MOT_FWD                   ; no: drive straight
             BRA   FS_EXIT
* E-F fine steering (USE_EF = 1): veer back towards the centre   *
FS_USE_EF    LDAA  SENSOR_LINE
             CMPA  #EF_HI
             BHI   FS_HIGH
             CMPA  #EF_LO
             BLO   FS_LOW
             JSR   MOT_FWD                   ; inside the band: drive straight
             BRA   FS_EXIT
FS_HIGH      JSR   VEER_LEFT                 ; reading high: veer left
             BRA   FS_EXIT
FS_LOW       JSR   VEER_RIGHT                ; reading low: veer right
FS_EXIT      RTS

;***************************************************************
*  JUNC_FWD: drive straight for T_JFWD, then start the pivot so   *
*  the robot turns about the junction                             *
;***************************************************************
JUNC_FWD_ST  LDAA  TOF_COUNTER               ; time up yet?
             SUBA  T_ALARM
             BMI   JF_EXIT                   ; not yet
             LDAA  #T_TURN_90
             JSR   INIT_ROTATE               ; pivot in the direction set in ROT_DIR
             MOVB  #ROTATE,CRNT_STATE
JF_EXIT      RTS

;***************************************************************
*  ROTATE: pivot for the time set by the caller (T_TURN_90 or     *
*  T_SPIN_180), then return to following the line.                *
;***************************************************************
ROTATE_ST    LDAA  TOF_COUNTER               ; turn time up yet?
             SUBA  T_ALARM
             BMI   RO_EXIT                   ; not yet: keep turning
             JSR   INIT_FOLLOW               ; done: follow the line again
             MOVB  #FOLLOW,CRNT_STATE
RO_EXIT      RTS

;***************************************************************
*  BACKUP: reverse for T_BACKUP, then turn around (pivot right)   *
;***************************************************************
BACKUP_ST    LDAA  TOF_COUNTER               ; time up yet?
             SUBA  T_ALARM
             BMI   BU_EXIT                   ; not yet
             MOVB  #1,ROT_DIR                ; turn around, pivoting right
             LDAA  #T_SPIN_180
             JSR   INIT_ROTATE
             MOVB  #ROTATE,CRNT_STATE
BU_EXIT      RTS

;***************************************************************
*  DONE / LOST: motors off. Front bumper pressed -> start a new   *
*  run (WAIT_REL) with the maze memory cleared.                   *
;***************************************************************
STOPPED_ST   JSR   MOT_OFF
             BRSET PORTAD0,$04,SP_EXIT       ; front not pressed: stay stopped
             MOVB  #WAIT_REL,CRNT_STATE
SP_EXIT      RTS

;***************************************************************
*  State initialisation routines (run once, on entering a state)  *
;***************************************************************
INIT_RUN     CLR   JUNC_NUM                  ; clear the maze memory
             CLR   RETRY
             CLR   RETURNING
             CLR   RET_IDX
             CLR   LAST_CHOICE
             CLR   LAST_STEER
             RTS

INIT_FOLLOW  JSR   MOT_FWD
             CLR   JUNC_ARMED                ; re-armed once B and D are over the floor
             CLR   OFFLINE
             RTS

INIT_JFWD    JSR   MOT_FWD
             LDAA  #T_JFWD
             JSR   SET_ALARM
             RTS

INIT_BACKUP  JSR   MOT_REV
             LDAA  #T_BACKUP
             JSR   SET_ALARM
             RTS

; Passed: ACCA = pivot time (ticks), ROT_DIR = direction
INIT_ROTATE  JSR   SET_ALARM
             TST   ROT_DIR
             BNE   IR_RIGHT
             JSR   PIVOT_LEFT
             BRA   IR_EXIT
IR_RIGHT     JSR   PIVOT_RIGHT
IR_EXIT      RTS

;***************************************************************
*  SET_ALARM: T_ALARM = now + ACCA ticks                          *
*  Checking it: LDAA TOF_COUNTER / SUBA T_ALARM / BMI not_yet     *
*  This is a ">=" test that still works when the counter wraps.  *
*  An equality test (BEQ) is not safe here: one MAIN pass        *
*  (~55 ms) is longer than one tick (43.7 ms), so the exact      *
*  value can be skipped. Works for times up to 127 ticks (5.5 s).*
;***************************************************************
SET_ALARM    ADDA  TOF_COUNTER
             STAA  T_ALARM
             RTS

;***************************************************************
*  Motor routines                                                 *
*    PT5 = starboard (right) on, PT4 = port (left) on             *
*    PA1 = starboard direction, PA0 = port direction (1 = rev)    *
;***************************************************************
MOT_OFF      BCLR  PTT,%00110000             ; both off
             RTS

MOT_FWD      BCLR  PORTA,%00000011           ; both forward
             BSET  PTT,%00110000             ; both on
             RTS

MOT_REV      BSET  PORTA,%00000011           ; both reverse
             BSET  PTT,%00110000             ; both on
             RTS

PIVOT_LEFT   BSET  PORTA,%00000001           ; left wheel back
             BCLR  PORTA,%00000010           ; right wheel forward
             BSET  PTT,%00110000             ; both on
             RTS

PIVOT_RIGHT  BCLR  PORTA,%00000001           ; left wheel forward
             BSET  PORTA,%00000010           ; right wheel back
             BSET  PTT,%00110000             ; both on
             RTS

VEER_LEFT    BCLR  PORTA,%00000011           ; forward, left wheel off
             BCLR  PTT,%00010000
             BSET  PTT,%00100000
             CLR   LAST_STEER                ; remember: last veered left
             RTS

VEER_RIGHT   BCLR  PORTA,%00000011           ; forward, right wheel off
             BSET  PTT,%00010000
             BCLR  PTT,%00100000
             MOVB  #1,LAST_STEER             ; remember: last veered right
             RTS

;***************************************************************
*  CLASSIFY: compare each pattern sensor to its threshold         *
*  Returns: SENSOR_DARK with a DARK_x bit set for each dark one   *
;***************************************************************
CLASSIFY     CLRB
             LDAA  SENSOR_BOW
             CMPA  #THRESH_A
             BLS   CL_NOT_A                  ; at or below threshold = floor
             ORAB  #DARK_A
CL_NOT_A     LDAA  SENSOR_PORT
             CMPA  #THRESH_B
             BLS   CL_NOT_B
             ORAB  #DARK_B
CL_NOT_B     LDAA  SENSOR_MID
             CMPA  #THRESH_C
             BLS   CL_NOT_C
             ORAB  #DARK_C
CL_NOT_C     LDAA  SENSOR_STBD
             CMPA  #THRESH_D
             BLS   CL_NOT_D
             ORAB  #DARK_D
CL_NOT_D     STAB  SENSOR_DARK
             RTS

;***************************************************************
*  Update Display                                                 *
*   Line 1: current state, battery voltage                        *
*   Line 2: junctions recorded, last turn (L/S/R), and status     *
*           (EXPLORE / RETRY / RETURN)                            *
*   TEST_MODE 0: line 2 shows the raw sensor readings in hex.     *
*   The ALIVE indicator is the LED on PT6, toggled in MAIN.       *
;***************************************************************
UPDT_DISPL   LDAA  #$80                      ; line 1, col 0: state name
             JSR   cmd2LCD
             LDAB  CRNT_STATE                ; state x 8 = offset into tab
             LSLB
             LSLB
             LSLB
             LDX   #tab
             ABX
             JSR   putsLCD

             MOVB  #$90,ATDCTL5              ; start an A/D sequence from channel 0 (battery)
             BRCLR ATDSTAT0,$80,*            ; wait until the sequence is complete
             LDAA  ATDDR0L                   ; battery reading into A
             LDAB  #39                       ; millivolts = reading x 39 + 600
             MUL
             ADDD  #600
             JSR   int2BCD                   ; split into decimal digits
             JSR   BCD2ASC                   ; and convert them to characters
             LDAA  #$8F                      ; line 1, col 15: volts as xx.x
             JSR   cmd2LCD
             LDAA  TEN_THOUS
             JSR   putcLCD
             LDAA  THOUSANDS
             JSR   putcLCD
             LDAA  #'.'
             JSR   putcLCD
             LDAA  HUNDREDS
             JSR   putcLCD

             LDAA  #TEST_MODE                ; TEST_MODE 0: show the sensors instead
             BNE   UD_MAZE
             JSR   SHOW_SENSORS
             BRA   UD_EXIT

UD_MAZE      LDAA  #$C4                      ; line 2, col 4: junctions recorded
             JSR   cmd2LCD
             LDX   #HEX_TABLE
             LDAB  JUNC_NUM
             ABX
             LDAA  0,X
             JSR   putcLCD

             LDAA  #$CB                      ; col 11: last turn
             JSR   cmd2LCD
             LDAA  LAST_CHOICE
             JSR   CHOICE_CHAR
             JSR   putcLCD

             LDAA  #$CD                      ; col 13: what it's doing
             JSR   cmd2LCD
             LDAB  #0                        ; EXPLORE
             TST   RETRY
             BEQ   UD_NOT_RETRY
             LDAB  #8                        ; RETRY
UD_NOT_RETRY TST   RETURNING
             BEQ   UD_NOT_RET
             LDAB  #16                       ; RETURN
UD_NOT_RET   LDX   #modetab
             ABX
             JSR   putsLCD
UD_EXIT      RTS

;***************************************************************
*  SHOW_SENSORS (TEST_MODE 0): raw sensor readings in hex, line 2 *
;***************************************************************
SHOW_SENSORS LDAA  #$C1                      ; A at col 1
             JSR   cmd2LCD
             LDAA  SENSOR_BOW
             JSR   PUT_HEX
             LDAA  #$C5                      ; B at col 5
             JSR   cmd2LCD
             LDAA  SENSOR_PORT
             JSR   PUT_HEX
             LDAA  #$C9                      ; C at col 9
             JSR   cmd2LCD
             LDAA  SENSOR_MID
             JSR   PUT_HEX
             LDAA  #$CD                      ; D at col 13
             JSR   cmd2LCD
             LDAA  SENSOR_STBD
             JSR   PUT_HEX
             LDAA  #$D1                      ; E-F at col 17
             JSR   cmd2LCD
             LDAA  SENSOR_LINE
             JSR   PUT_HEX
             RTS

;***************************************************************
*  CHOICE_CHAR: ACCA = OPT_x -> ACCA = 'L', 'S', 'R' or '-'       *
;***************************************************************
CHOICE_CHAR  CMPA  #OPT_L
             BNE   CC_NOT_L
             LDAA  #'L'
             BRA   CC_EXIT
CC_NOT_L     CMPA  #OPT_S
             BNE   CC_NOT_S
             LDAA  #'S'
             BRA   CC_EXIT
CC_NOT_S     CMPA  #OPT_R
             BNE   CC_NONE
             LDAA  #'R'
             BRA   CC_EXIT
CC_NONE      LDAA  #'-'
CC_EXIT      RTS

;***************************************************************
*               Guider LEDs ON / OFF                              *
* ON = readings with the floor lit; OFF = ambient light only.     *
* Only PORTA bit 5 changes (BSET/BCLR leave the motor bits alone) *
;***************************************************************
G_LEDS_ON    BSET  PORTA,%00100000           ; Set bit 5
             RTS

G_LEDS_OFF   BCLR  PORTA,%00100000           ; Clear bit 5
             RTS

;***************************************************************
*               Read Sensors                                      *
* Reads sensors 0-4 into SENSOR_LINE..SENSOR_STBD.                *
* For each one: select it, wait SETTLE for the slow CdS cell,    *
* convert on AN1, store the result, move the pointer on.         *
* Takes 5 x SETTLE x 50 us in total (50 ms at SETTLE = 200).     *
* Passed: nothing   Returns: the 5 sensor bytes                    *
;***************************************************************
READ_SENSORS CLR   SENSOR_NUM                ; Select sensor number 0
             LDX   #SENSOR_LINE              ; Point at the start of the sensor array

RS_MAIN_LOOP LDAA  SENSOR_NUM                ; Select the correct sensor input
             JSR   SELECT_SENSOR             ; on the hardware
             LDY   #SETTLE                   ; wait for the sensor to settle
             JSR   del_50us

             LDAA  #%10000001                ; Start A/D conversion on AN1
             STAA  ATDCTL5
             BRCLR ATDSTAT0,$80,*            ; Repeat until A/D signals done

             LDAA  ATDDR0L                   ; A/D conversion is complete in ATDDR0L
             STAA  0,X                       ; so copy it to the sensor register
             CPX   #SENSOR_STBD              ; If this is the last reading
             BEQ   RS_EXIT                   ; Then exit

             INC   SENSOR_NUM                ; Else, increment the sensor number
             INX                             ; and the pointer into the sensor array
             BRA   RS_MAIN_LOOP              ; and do it again

RS_EXIT      RTS

;***************************************************************
*               Select Sensor                                     *
* Puts the sensor number in ACCA onto PORTA bits 2-4, without     *
* touching the motor direction bits (0,1) or LED enable (5).      *
* Passed: sensor number in ACCA   Side effects: ACCA is changed   *
;***************************************************************
SELECT_SENSOR PSHA                           ; Save the sensor number for the moment
             LDAA  PORTA                     ; Clear the sensor selection bits to zeros
             ANDA  #%11100011                ;
             STAA  TEMP                      ; and save it into TEMP
             PULA                            ; Get the sensor number
             ASLA                            ; Shift the selection number left, twice
             ASLA                            ;
             ANDA  #%00011100                ; Clear irrelevant bit positions
             ORAA  TEMP                      ; OR it into the sensor bit positions
             STAA  PORTA                     ; Update the hardware
             RTS

;***************************************************************
*               Print a byte as 2 hex digits                      *
* Passed: the byte in ACCA (cursor already positioned)            *
;***************************************************************
PUT_HEX      JSR   BIN2ASC                   ; A = high digit char, B = low digit char
             PSHB                            ; keep the low digit safe
             JSR   putcLCD                   ; print the high digit
             PULA                            ; low digit into A
             JSR   putcLCD                   ; print it
             RTS

;***************************************************************
*               Binary to ASCII                                   *
* Converts an 8 bit binary value in ACCA to the equivalent ASCII  *
* 2 character string in accumulator D. Uses a table-driven method.*
* Passed: Binary value in ACCA                                    *
* Returns: ASCII Character string in D                            *
* Side Fx: ACCB and X are destroyed                               *
;***************************************************************
HEX_TABLE    FCC   '0123456789ABCDEF'        ; Table for converting values

BIN2ASC      PSHA                            ; Save a copy of the input number on the stack
             TAB                             ; and copy it into ACCB
             ANDB  #%00001111                ; Strip off the upper nibble of ACCB
             CLRA                            ; D now contains 000n where n is the LSnibble
             ADDD  #HEX_TABLE                ; Set up for indexed load
             XGDX
             LDAA  0,X                       ; Get the LSnibble character

             PULB                            ; Retrieve the input number into ACCB
             PSHA                            ; and push the LSnibble character in its place
             RORB                            ; Move the upper nibble of the input number
             RORB                            ; into the lower nibble position.
             RORB
             RORB
             ANDB  #%00001111                ; Strip off the upper nibble
             CLRA                            ; D now contains 000n where n is the MSnibble
             ADDD  #HEX_TABLE                ; Set up for indexed load
             XGDX
             LDAA  0,X                       ; Get the MSnibble character into ACCA
             PULB                            ; Retrieve the LSnibble character into ACCB
             RTS

; Utility routines
;***************************************************************
* Initialization of the LCD: 8-bit data width, 2-line display,  *
* turn on display, cursor and blinking off. Shift cursor right. *
;***************************************************************
initLCD      BSET  DDRB,%11111111            ; configure pins PB7-PB0 for output
             BSET  DDRJ,%11000000            ; configure pins PJ7,PJ6 for output
             LDY   #2000                     ; wait for LCD to be ready
             JSR   del_50us
             LDAA  #$38                      ; set 8-bit data, 2-line display
             JSR   cmd2LCD
             LDAA  #$0C                      ; display on, cursor off, blinking off
             JSR   cmd2LCD
             LDAA  #$06                      ; move cursor right after entering a character
             JSR   cmd2LCD
             RTS

;***************************************************************
* Clear display and home cursor *
;***************************************************************
clrLCD       LDAA  #$01                      ; clear cursor and return to home position
             JSR   cmd2LCD
             LDY   #40                       ; wait until "clear cursor" command is complete
             JSR   del_50us
             RTS

;***************************************************************
del_50us     PSHX                            ; (2 E-clk) Protect the X register
eloop        LDX   #300                      ; (2 E-clk) Initialize the inner loop counter
iloop        NOP                             ; (1 E-clk) No operation
             DBNE  X,iloop                   ; (3 E-clk) If the inner cntr not 0, loop again
             DBNE  Y,eloop                   ; (3 E-clk) If the outer cntr not 0, loop again
             PULX                            ; (3 E-clk) Restore the X register
             RTS                             ; (5 E-clk) Else return

;***************************************************************
* This function sends a command in accumulator A to the LCD *
;***************************************************************
cmd2LCD:     BCLR  LCD_CNTR,LCD_RS           ; select the LCD Instruction Register (IR)
             JSR   dataMov                   ; send data to IR
             RTS

;***************************************************************
* This function outputs a NULL-terminated string pointed to by X *
;***************************************************************
putsLCD      LDAA  1,X+                      ; get one character from the string
             BEQ   donePS                    ; reach NULL character?
             JSR   putcLCD
             BRA   putsLCD
donePS       RTS

;***************************************************************
* This function outputs the character in accumulator in A to LCD *
;***************************************************************
putcLCD      BSET  LCD_CNTR,LCD_RS           ; select the LCD Data register (DR)
             JSR   dataMov                   ; send data to DR
             RTS

;***************************************************************
* This function sends data to the LCD IR or DR depending on RS *
;***************************************************************
dataMov      BSET  LCD_CNTR,LCD_E            ; pull the LCD E-signal high
             STAA  LCD_DAT                   ; send all 8 bits of data to LCD
             BCLR  LCD_CNTR,LCD_E            ; pull the LCD E-signal low to complete the write oper.
             LDY   #1                        ; adding this delay will complete the internal
             JSR   del_50us                  ; operation for most instructions
             RTS

;***************************************************************
* This function initializes the A/D converter *
;***************************************************************
initAD       MOVB  #$C0,ATDCTL2              ; power up AD, select fast flag clear
             LDY   #1                        ; 1 x 50us
             JSR   del_50us                  ; wait for 50 us
             MOVB  #$00,ATDCTL3              ; 8 conversions in a sequence
             MOVB  #$85,ATDCTL4              ; res=8, conv-clks=2, prescal=12
             BSET  ATDDIEN,$0C               ; configure pins AN03,AN02 as digital inputs
             RTS

;***************************************************************
* Integer to BCD Conversion Routine
* This routine converts a 16 bit binary number in .D into
* BCD digits in BCD_BUFFER.
;***************************************************************
int2BCD      XGDX                            ; Save the binary number into .X
             LDAA  #0                        ; Clear the BCD_BUFFER
             STAA  TEN_THOUS
             STAA  THOUSANDS
             STAA  HUNDREDS
             STAA  TENS
             STAA  UNITS
             STAA  BCD_SPARE
             STAA  BCD_SPARE+1
;***************************************************************
             CPX   #0                        ; Check for a zero input
             BEQ   CON_EXIT                  ; and if so, exit
;***************************************************************
             XGDX                            ; Not zero, get the binary number back to .D as dividend
             LDX   #10                       ; Setup 10 (Decimal!) as the divisor
             IDIV                            ; Divide: Quotient is now in .X, remainder in .D
             STAB  UNITS                     ; Store remainder
             CPX   #0                        ; If quotient is zero,
             BEQ   CON_EXIT                  ; then exit
;***************************************************************
             XGDX                            ; else swap first quotient back into .D
             LDX   #10                       ; and setup for another divide by 10
             IDIV
             STAB  TENS
             CPX   #0
             BEQ   CON_EXIT
;***************************************************************
             XGDX                            ; Swap quotient back into .D
             LDX   #10                       ; and setup for another divide by 10
             IDIV
             STAB  HUNDREDS
             CPX   #0
             BEQ   CON_EXIT
;***************************************************************
             XGDX                            ; Swap quotient back into .D
             LDX   #10                       ; and setup for another divide by 10
             IDIV
             STAB  THOUSANDS
             CPX   #0
             BEQ   CON_EXIT
;***************************************************************
             XGDX                            ; Swap quotient back into .D
             LDX   #10                       ; and setup for another divide by 10
             IDIV
             STAB  TEN_THOUS
;***************************************************************
CON_EXIT     RTS                             ; Done the conversion

;***************************************************************
*       BCD to ASCII Conversion Routine
* This routine converts the BCD number in the BCD_BUFFER
* into ascii format, with leading zero suppression.
* Leading zeros are converted into space characters.
* The flag 'NO_BLANK' starts cleared and is set once a non-zero
* digit has been detected.
* The 'units' digit is never blanked, even if it and all the
* preceding digits are zero.
* Peter Hiscocks
;***************************************************************
BCD2ASC      LDAA  #0                        ; Initialize the blanking flag
             STAA  NO_BLANK
;***************************************************************
C_TTHOU      LDAA  TEN_THOUS                 ; Check the 'ten_thousands' digit
             ORAA  NO_BLANK
             BNE   NOT_BLANK1
;***************************************************************
ISBLANK1     LDAA  #' '                      ; It's blank
             STAA  TEN_THOUS                 ; so store a space
             BRA   C_THOU                    ; and check the 'thousands' digit
;***************************************************************
NOT_BLANK1   LDAA  TEN_THOUS                 ; Get the 'ten_thousands' digit
             ORAA  #$30                      ; Convert to ascii
             STAA  TEN_THOUS
             LDAA  #$1                       ; Signal that we have seen a 'non-blank' digit
             STAA  NO_BLANK
;***************************************************************
C_THOU       LDAA  THOUSANDS                 ; Check the thousands digit for blankness
             ORAA  NO_BLANK                  ; If it's blank and 'no-blank' is still zero
             BNE   NOT_BLANK2
;***************************************************************
ISBLANK2     LDAA  #' '                      ; Thousands digit is blank
             STAA  THOUSANDS                 ; so store a space
             BRA   C_HUNS                    ; and check the hundreds digit
;***************************************************************
NOT_BLANK2   LDAA  THOUSANDS                 ; (similar to 'ten_thousands' case)
             ORAA  #$30
             STAA  THOUSANDS
             LDAA  #$1
             STAA  NO_BLANK
;***************************************************************
C_HUNS       LDAA  HUNDREDS                  ; Check the hundreds digit for blankness
             ORAA  NO_BLANK                  ; If it's blank and 'no-blank' is still zero
             BNE   NOT_BLANK3
;***************************************************************
ISBLANK3     LDAA  #' '                      ; Hundreds digit is blank
             STAA  HUNDREDS                  ; so store a space
             BRA   C_TENS                    ; and check the tens digit
;***************************************************************
NOT_BLANK3   LDAA  HUNDREDS                  ; (similar to 'ten_thousands' case)
             ORAA  #$30
             STAA  HUNDREDS
             LDAA  #$1
             STAA  NO_BLANK
;***************************************************************
C_TENS       LDAA  TENS                      ; Check the tens digit for blankness
             ORAA  NO_BLANK                  ; If it's blank and 'no-blank' is still zero
             BNE   NOT_BLANK4
;***************************************************************
ISBLANK4     LDAA  #' '                      ; Tens digit is blank
             STAA  TENS                      ; so store a space
             BRA   C_UNITS                   ; and check the units digit
;***************************************************************
NOT_BLANK4   LDAA  TENS                      ; (similar to 'ten_thousands' case)
             ORAA  #$30
             STAA  TENS
;***************************************************************
C_UNITS      LDAA  UNITS                     ; No blank check necessary, convert to ascii
             ORAA  #$30
             STAA  UNITS
;***************************************************************
             RTS                             ; We're done

;***************************************************************
* Enable Timer Overflow: start TCNT, clear TOF, enable TOI,     *
* prescale = 16 -> one overflow every 43.7 ms (~23 Hz)           *
;***************************************************************
ENABLE_TOF   LDAA  #%10000000
             STAA  TSCR1                     ; Enable TCNT
             STAA  TFLG2                     ; Clear TOF
             LDAA  #%10000100                ; Enable TOI and select prescale factor equal to 16
             STAA  TSCR2
             RTS

;***************************************************************
* Timer Overflow ISR - runs every time TCNT overflows            *
;***************************************************************
TOF_ISR      INC   TOF_COUNTER               ; Increment the overflow count
             LDAA  #%10000000                ; Clear
             STAA  TFLG2                     ; TOF
             RTI

;***************************************************************
*         Interrupt Vectors                                       *
;***************************************************************
             ORG   $FFFE
             DC.W  Entry                     ; Reset Vector
             ORG   $FFDE
             DC.W  TOF_ISR                   ; Timer Overflow Interrupt Vector
