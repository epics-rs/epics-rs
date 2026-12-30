/*  xia_slit - XIA HSC-1 Sequence Application

 
 Calling seqeunce:
    seq &xia_slit,"name=hsc1,P=pfx:,HSC=hsc1:S,pfx:serial9"
 

 Where:
    P   = Prefix of database and sequencer
    HSC = Hardware controller ID (i.e. hsc1:,hsc2:)
    S   = Asyn record for communication


 Developer notes:
    1) Includes Pete's modification for new ID string format
       (XIA dropped the leading zero)
    2) Wish list for XIAHSC:
        - motor velocity control
        - gear backlash setting
        - motor record interface
        - progress indication (not provided on device)
        - support for INQUIRY command
        - user coordinates
        - user can change which serial port to use
        - motor record interface
    3) VxWorks usage:
        - ld < xia_slit.o
          seq &xia_slit "name=hsc1, S=ito:serial:b0, P=ito:, HSC=hsc1:"
        - type td "hsc1" to kill the running sequence program.
    4) Alias support:
        - In order to support aliases, some controllers need to have
          bit 6 of the control set to TRUE. When the bit is set, the
          module responds with the alias; otherwise it reponds with
          the module ID. See page 11 in the user's manual for a
          description of the control word.


 Source control info:
    Modified by:    dkline
                    2008/07/03 19:19:34
                    1.11

 =============================================================================
 History:
 Author: Pete Jemian / Tim Mooney
 -----------------------------------------------------------------------------
 YYYY.MM.DD P/T - Originally developed by Pete Jemain, then modified by
                  Tim Mooney to make it scannable by incorporating the BUSY
                  record.
 2009.08.11 DMK - Corrected a problem where the horizontal axis BUSY record
                  would never change to done.
                - Incorporated the "seqPVmacros.h" include file. (macros that
                  connect to PVs.)
                - Reformmated source code for clarity and consistency. Replaced
                  all TABs with 4 spaces.
                - Increased FIFO size.
                - Added check if asynOption is supported. If not, there is no
                  need to initialize the serial port parameters (i.e. baud).
                  This may indicate that communications is through a device
                  server of some kind (i.e. Moxa or Cyclades).
                - Added INIT_FIFO() to clear the FIFO pointers before reading
                  data from the HSC.
                - Alias are now supported (see note #4). Supported formats are
                  either XIAHSC-C-NNNN, C-NNNN, or CNNNN.
                - Tested communication using a Moxa NPort-5410 device server.
                - Added the following query commands for both horizontal and
                  vertical slits.The PVs associated with the readbacks are
                  updated as well. Refer to the user's manual (page 10) for
                  additional information regarding the HSC1 memory parameters.
                  - Read outer motion limit.
                  - Read origin position.
                  - Read motor step delay.
                  - Read gear backlash. 
                  - Read control word.
 -----------------------------------------------------------------------------

 */

program xia_slit("name=hsc1,P=pfx:,HSC=hsc1:,S=pfx:serial9")


option +d;  /* Turn on run-time debug messages */
option -c;  /* Begin execution before PV connections complete */
option +r;  /* Make the run-time code reentrant */
option -w;  /* Suppress SNC warnings */


%%#include <stdio.h>
%%#include <math.h>
%%#include <string.h>
%% #include <epicsThread.h>
%% #include <epicsTime.h>

%% static double putTime(epicsTimeStamp at) { return at.secPastEpoch + at.nsec / 1e9; }
%% static double timeNow(void) { epicsTimeStamp now; epicsTimeGetCurrent(&now); return putTime(now); }
%% static double upTime(void) { return epicsMonotonicGet() / 1e9; }
#include "hsc1Answer.h"
#include "seqPVmacros.h"


/*
 * Assignments
 */
#define SCAN_PASSIVE        (0)
#define SCAN_RAPID          (7)
#define TMOD_WRITE_READ     (0)
#define TMOD_WRITE          (1)
#define TMOD_READ           (2)
#define IEOS                ("\r\n")    /* was 10 for serial record */
#define OEOS                ("\r")      /* was 13 for serial record */
#define ORIENT_LEFT_RIGHT   (0)
#define ORIENT_RIGHT_LEFT   (1)
#define ORIENT_TOP_BOTTOM   (0)
#define ORIENT_BOTTOM_TOP   (1)
#define MOTOR_IDLE          (0)
#define MOTOR_BUSY          (1)
#define STOP_IDLE           (0)
#define STOP_STOP           (1)
#define CALIBRATE_DONE      (0)
#define CALIBRATE_START     (1)

#define BAUD_9600           (6)     /* was 5 for serial record */
#define DBIT_8              (4)     /* was 3 for serial record */
#define SBIT_1              (1)     /* was 0 for serial record */
#define PRTY_NONE           (1)     /* was 0 for serial record */
#define FCTL_NONE           (1)     /* was 0 for serial record */

#define DONE                (0)
#define BUSY                (1)
#define SUPPORTED           (1)
#define STEPS_PER_mm        (400.0)
#define FIFO_SIZE           200     /* this requires *no* brackets */

#define MOVE_TIMEOUT                (5*60.0)
#define IDLE_POLL_INTERVAL          (30)
#define MOVING_POLL_INTERVAL        (0.2)

/*
 * there are 14 error messages from the HSC
 * (numbered in HSC from 0-13, I move them to 1-14)
 * error 0 means no error
 */
#define NO_ERROR            (0)
#define ERROR_SOFT_LIMITS   (15)
#define ERROR_UNKNOWN       (16)
#define ERROR_BAD_ID        (17)
#define ERROR_COMM_ERROR    (18)
#define COMM_ERROR_LOCATES  (3)     /* in a row, then an axis is lost */
#define STRANGE_TEXTS       (10)    /* in a row, then there is no answer */
#define LATE_ANSWER         (5.0)   /* seconds until a late one has come */
#define KILL_TIME           (0.5)   /* seconds until a stopped axis stands */
#define KILL_POLL_INTERVAL  (1)     /* for an axis that has not answered since */
#define KILL_OPEN   (kill_due || h_killed || v_killed)
#define TIMEOUT_TICKS       (30)    /*15*/   /* wait up to 0.5 (was 0.25) seconds */

/* HSC memory write commands (WR) */
#define HSC1_WR_OUTER_MOTION_LIMIT  ("W 1 %d")
#define HSC1_WR_ORIGIN_POSITION     ("W 2 %d")
#define HSC1_WR_MOTOR_STEP_DELAY    ("W 5 %d")
#define HSC1_WR_GEAR_BACKLASH       ("W 6 %d")
#define HSC1_WR_CONTROL_WORD        ("W 7 %d")

/* HSC memory read commands (RD) */
#define HSC1_RD_OUTER_MOTION_LIMIT  ("R 1")
#define HSC1_RD_ORIGIN_POSITION     ("R 2")
#define HSC1_RD_MOTOR_A_POSITION    ("R 3")
#define HSC1_RD_MOTOR_B_POSITION    ("R 4")
#define HSC1_RD_MOTOR_STEP_DELAY    ("R 5")
#define HSC1_RD_GEAR_BACKLASH       ("R 6")
#define HSC1_RD_CONTROL_WORD        ("R 7")

/* HSC commands */
#define HSC1_KILL_MOVEMENT          ("K")
#define HSC1_MODULE_INQUERY         ("I")
#define HSC1_POSITION_INQUIRY       ("P")
#define HSC1_CALIBRATE_IMMEDIATE    ("0 I")

/* HSC control/status word (CSW) */
#define HSC1_CSW_PWRLVL             (0x03)      /* Power level 0=lo,1=med,2=hi */
#define HSC1_CSW_LIMITS             (0x04)      /* Limits enabled */
#define HSC1_CSW_BANNER             (0x08)      /* Print intro banner */
#define HSC1_CSW_ECHO               (0x10)      /* Command echo */
#define HSC1_CSW_LOCK               (0x20)      /* Lock buttons */
#define HSC1_CSW_ALIAS              (0x40)      /* Use alias as ID */
#define HSC1_CSW_TEXT               (0x80)      /* Print error text */


/*
 * Asyn record (was "generic serial record")
 */
PV(string,s_ainp,"{S}.AINP",EvFlag);        /* ASCII input */
PV(string,s_answer,"{S}.AINP",NoMon);       /* the same, for PROCESS_HSC */
PV(string,s_tinp,"{S}.TINP",Monitor);       /* Translated input */
PV(string,s_aout,"{S}.AOUT",NoMon);         /* ASCII output */
PV(string,s_ieos,"{S}.IEOS",NoMon);         /* Input EOS */
PV(string,s_oeos,"{S}.OEOS",NoMon);         /* Output EOS */

PV(double,s_tmot,"{S}.TMOT",Monitor);       /* Timeout */

PV(short,s_ofmt,"{S}.OFMT",NoMon);          /* Output EOS format */
PV(short,s_ifmt,"{S}.IFMT",NoMon);          /* Input EOS format */
PV(short,s_port,"{S}.PORT",NoMon);          /* Asyn port name */
PV(short,s_tmod,"{S}.TMOD",NoMon);          /* Transfer mode */
PV(short,s_scan,"{S}.SCAN",NoMon);          /* Scan */
PV(short,s_nrrd,"{S}.NRRD",NoMon);          /* Requested return length */
PV(int,s_nawt,"{S}.NAWT",NoMon);            /* Length written */

PV(short,s_proc,"{S}.PROC",NoMon);          /* Processing */

PV(int,s_sevr,"{S}.SEVR",Monitor);          /* Severity */
PV(int,s_optioniv,"{S}.OPTIONIV",NoMon);    /* asynOption is valid */

PV(short,s_baud,"{S}.BAUD",NoMon);          /* Baud rate */
PV(short,s_dbit,"{S}.DBIT",NoMon);          /* Data bits */
PV(short,s_sbit,"{S}.SBIT",NoMon);          /* Stop bits */
PV(short,s_prty,"{S}.PRTY",NoMon);          /* Parity bit */
PV(short,s_mctl,"{S}.MCTL",NoMon);          /* Modem control */
PV(short,s_fctl,"{S}.FCTL",NoMon);          /* Flow control */

PV(int,debug_flag,"{P}{HSC}debug",Monitor); /* Debug level */


/*
 * XIAHSC database 
 */
PV(string, port,    "{P}{HSC}port",    NoMon);
PV(string, hID,     "{P}{HSC}hID",     EvFlag);
PV(string, vID,     "{P}{HSC}vID",     EvFlag);
PV(short,  hOrient, "{P}{HSC}hOrient", EvFlag);
PV(short,  vOrient, "{P}{HSC}vOrient", EvFlag);

PV(short,  hBusy,         "{P}{HSC}hBusy",          NoMon);
PV(short,  h_Busy,        "{P}{HSC}h_Busy",         Monitor);
PV(short,  h_BusyOff,     "{P}{HSC}h_BusyOff.PROC", NoMon);
PV(short,  h_BusyOn,      "{P}{HSC}h_BusyOn.PROC",  NoMon);
PV(short,  h_BusyDisable, "{P}{HSC}h_BusyDisable",  NoMon);

PV(short,  vBusy,         "{P}{HSC}vBusy",          NoMon);
PV(short,  v_Busy,        "{P}{HSC}v_Busy",         Monitor);
PV(short,  v_BusyOff,     "{P}{HSC}v_BusyOff.PROC", NoMon);
PV(short,  v_BusyOn,      "{P}{HSC}v_BusyOn.PROC",  NoMon);
PV(short,  v_BusyDisable, "{P}{HSC}v_BusyDisable",  NoMon);

PV(short,  stop,      "{P}{HSC}stop",   Monitor);
evflag stop_mon;
syncQ stop to stop_mon 100;    /* also a stop that is released at once */
PV(short,  locate,    "{P}{HSC}locate", Monitor);
PV(short,  init,      "{P}{HSC}init",   Monitor);
PV(short,  enable,    "{P}{HSC}enable", Monitor);
PV(short,  calibrate, "{P}{HSC}calib",  Monitor);

/* HSC1 outer limit */
PV(int,    hOuterLimit,     "{P}{HSC}hOuterLimitLI",    Monitor);
PV(int,    vOuterLimit,     "{P}{HSC}vOuterLimitLI",    Monitor);

/* HSC1 origin position */
PV(int,    hOrigin,         "{P}{HSC}hOriginLI",        Monitor);
PV(int,    vOrigin,         "{P}{HSC}vOriginLI",        Monitor);

/* HSC1 motor step delay */
PV(int,    hStepDelay,      "{P}{HSC}hStepDelayLI",     Monitor);
PV(int,    vStepDelay,      "{P}{HSC}vStepDelayLI",     Monitor);

/* HSC1 gear backlash */
PV(int,    hGearBacklash,   "{P}{HSC}hGearBacklashLI",  Monitor);
PV(int,    vGearBacklash,   "{P}{HSC}vGearBacklashLI",  Monitor);

/* HSC1 status word */
PV(int,    hStPwr,      "{P}{HSC}hStatPwrMI",   Monitor);
PV(int,    hStLmts,     "{P}{HSC}hStatLmtsBI",  Monitor);
PV(int,    hStBan,      "{P}{HSC}hStatBanBI",   Monitor);
PV(int,    hStEcho,     "{P}{HSC}hStatEchoBI",  Monitor);
PV(int,    hStLock,     "{P}{HSC}hStatLockBI",  Monitor);
PV(int,    hStAlias,    "{P}{HSC}hStatAliasBI", Monitor);
PV(int,    hStText,     "{P}{HSC}hStatTextBI",  Monitor);

PV(int,    vStPwr,      "{P}{HSC}vStatPwrMI",   Monitor);
PV(int,    vStLmts,     "{P}{HSC}vStatLmtsBI",  Monitor);
PV(int,    vStBan,      "{P}{HSC}vStatBanBI",   Monitor);
PV(int,    vStEcho,     "{P}{HSC}vStatEchoBI",  Monitor);
PV(int,    vStLock,     "{P}{HSC}vStatLockBI",  Monitor);
PV(int,    vStAlias,    "{P}{HSC}vStatAliasBI", Monitor);
PV(int,    vStText,     "{P}{HSC}vStatTextBI",  Monitor);


/* slit positions
 * Note - we want to be notified when a client writes to these positions,
 * so we define an event associated with them.  Each slit position forward
 * links to a <position>_event record, which posts a monitor every time it
 * processes (MDEL=-1).  But sometimes we will want to write to the positions,
 * and we don't want to get events from these writes, because we would then
 * have to distinguish client events from our write-back events.  The database
 * is constructed so we can write to, e.g., load_l, which will disable l_event,
 * write to l, and then re-enable l_event. 
 * The values are queued: a client's put just before a write of ours is not
 * lost behind it. 
 */ 
/* C defect: the *_RB readbacks were monitored, so update_positions and
 * the targets it loads could read back a late echo of an earlier locate's
 * put in place of the reading just put. They are only put now:
 * a client's *_RB write inside a locate, which C took too, is dropped. */
PV(double, t,            "{P}{HSC}t",        Monitor);
syncQ t 100;
PV(double, t_event,      "{P}{HSC}t_event",  EvFlag);
PV(double, t_hi,         "{P}{HSC}t.HOPR",   Monitor);
PV(double, t_lo,         "{P}{HSC}t.LOPR",   Monitor);
PV(double, t_drvh,       "{P}{HSC}t.DRVH",   NoMon);
PV(double, t_drvl,       "{P}{HSC}t.DRVL",   NoMon);
PV(double, t_RB,         "{P}{HSC}tRB",      NoMon);
PV(double, load_t,       "{P}{HSC}load_t.B", NoMon);

PV(double, l,            "{P}{HSC}l",        Monitor);
syncQ l 100;
PV(double, l_event,      "{P}{HSC}l_event",  EvFlag);
PV(double, l_hi,         "{P}{HSC}l.HOPR",   Monitor);
PV(double, l_lo,         "{P}{HSC}l.LOPR",   Monitor);
PV(double, l_drvh,       "{P}{HSC}l.DRVH",   NoMon);
PV(double, l_drvl,       "{P}{HSC}l.DRVL",   NoMon);
PV(double, l_RB,         "{P}{HSC}lRB",      NoMon);
PV(double, load_l,       "{P}{HSC}load_l.B", NoMon);

PV(double, b,            "{P}{HSC}b",        Monitor);
syncQ b 100;
PV(double, b_event,      "{P}{HSC}b_event",  EvFlag);
PV(double, b_hi,         "{P}{HSC}b.HOPR",   Monitor);
PV(double, b_lo,         "{P}{HSC}b.LOPR",   Monitor);
PV(double, b_drvh,       "{P}{HSC}b.DRVH",   NoMon);
PV(double, b_drvl,       "{P}{HSC}b.DRVL",   NoMon);
PV(double, b_RB,         "{P}{HSC}bRB",      NoMon);
PV(double, load_b,       "{P}{HSC}load_b.B", NoMon);

PV(double, r,            "{P}{HSC}r",        Monitor);
syncQ r 100;
PV(double, r_event,      "{P}{HSC}r_event",  EvFlag);
PV(double, r_hi,         "{P}{HSC}r.HOPR",   Monitor);
PV(double, r_lo,         "{P}{HSC}r.LOPR",   Monitor);
PV(double, r_drvh,       "{P}{HSC}r.DRVH",   NoMon);
PV(double, r_drvl,       "{P}{HSC}r.DRVL",   NoMon);
PV(double, r_RB,         "{P}{HSC}rRB",      NoMon);
PV(double, load_r,       "{P}{HSC}load_r.B", NoMon);

PV(double, h0,           "{P}{HSC}h0",        Monitor);
syncQ h0 100;
PV(double, h0_event,     "{P}{HSC}h0_event",  EvFlag);
PV(double, h0_hi,        "{P}{HSC}h0.HOPR",   Monitor);
PV(double, h0_lo,        "{P}{HSC}h0.LOPR",   Monitor);
PV(double, h0_drvh,      "{P}{HSC}h0.DRVH",   NoMon);
PV(double, h0_drvl,      "{P}{HSC}h0.DRVL",   NoMon);
PV(double, h0_RB,        "{P}{HSC}h0RB",      NoMon);
PV(double, load_h0,      "{P}{HSC}load_h0.B", NoMon);

PV(double, v0,           "{P}{HSC}v0",        Monitor);
syncQ v0 100;
PV(double, v0_event,     "{P}{HSC}v0_event",  EvFlag);
PV(double, v0_hi,        "{P}{HSC}v0.HOPR",   Monitor);
PV(double, v0_lo,        "{P}{HSC}v0.LOPR",   Monitor);
PV(double, v0_drvh,      "{P}{HSC}v0.DRVH",   NoMon);
PV(double, v0_drvl,      "{P}{HSC}v0.DRVL",   NoMon);
PV(double, v0_RB,        "{P}{HSC}v0RB",      NoMon);
PV(double, load_v0,      "{P}{HSC}load_v0.B", NoMon);

PV(double, width,        "{P}{HSC}width",        Monitor);
syncQ width 100;
PV(double, width_event,  "{P}{HSC}width_event",  EvFlag);
PV(double, width_hi,     "{P}{HSC}width.HOPR",   Monitor);
PV(double, width_lo,     "{P}{HSC}width.LOPR",   Monitor);
PV(double, width_drvh,   "{P}{HSC}width.DRVH",   NoMon);
PV(double, width_drvl,   "{P}{HSC}width.DRVL",   NoMon);
PV(double, width_RB,     "{P}{HSC}widthRB",      NoMon);
PV(double, load_width,   "{P}{HSC}load_width.B", NoMon);

PV(double, height,       "{P}{HSC}height",        Monitor);
syncQ height 100;
PV(double, height_event, "{P}{HSC}height_event",  EvFlag);
PV(double, height_hi,    "{P}{HSC}height.HOPR",   Monitor);
PV(double, height_lo,    "{P}{HSC}height.LOPR",   Monitor);
PV(double, height_drvh,  "{P}{HSC}height.DRVH",   NoMon);
PV(double, height_drvl,  "{P}{HSC}height.DRVL",   NoMon);
PV(double, height_RB,    "{P}{HSC}heightRB",      NoMon);
PV(double, load_height,  "{P}{HSC}load_height.B", NoMon);

PV(int,    error,  "{P}{HSC}error",  NoMon);
PV(string, errMsg, "{P}{HSC}errMsg", NoMon);


/*  
 * local variables 
 */
char    myChar;
char*   SNLtaskName;
double  dScratch;
/*long    numWords;*/
int    numWords;
string  word1;
string  word2;
string  word3; 
string  word4;
string  word5;
string  word6;
int     step_delay;
int     backlash;
int     csw;
int     told;
int     h_state;
int     v_state;
int     h_silent;           /* locates in a row without a position or BUSY of the axis */
int     v_silent;
double  h_again;            /* the target in force was asked again then, or 0 */
double  v_again;
int     refused;
int     arrived;
int     was;
int     seen;
int     count;
/*long    pos_a;*/
/*long    pos_b;*/
int    pos_a;
int    pos_b;
double  pos_ag;
double  pos_bg;
double  center;
double  gap;
double  cut;
double  shown;
double  wrote;
double  made;
double  ours;
double  first;
double  voided;
double  zero_at;            /* the calibration tried and not done, or 0 */
/*
long    l_raw;
long    r_raw;
long    t_raw;
long    b_raw;
*/
int    raw_a;
int    raw_b;
string  id;
short   hasID;
string  hscErrors[14];
double  t_set;
double  t_ask;
double  t_at;
double  t_own_at;
double  t_old;
double  l_set;
double  l_ask;
double  l_at;
double  l_own_at;
double  l_old;
double  b_set;
double  b_ask;
double  b_at;
double  b_own_at;
double  b_old;
double  r_set;
double  r_ask;
double  r_at;
double  r_own_at;
double  r_old;
double  width_set;
double  width_ask;
double  width_at;
double  width_own_at;
double  width_old;
double  height_set;
double  height_ask;
double  height_at;
double  height_own_at;
double  height_old;
double  h0_set;
double  h0_ask;
double  h0_at;
double  h0_own_at;
double  h0_old;
double  v0_set;
double  v0_ask;
double  v0_at;
double  v0_own_at;
double  v0_old;
int     i;
int     delta;
int     init_delay;
int     ainp_fifo_write;
int     ainp_fifo_read;
int     h_last;             /* place of the last answer of h in the full FIFO */
int     v_last;
int     hsc_silent_reads;   /* questions without any text for an answer */
int     asking;             /* the questions to this axis were answered yet */
int     written;            /* the port wrote the last command */
double  kill_at;            /* upTime when all were to stop last */
int     kill_due;           /* a stop of all is still to be written */
double  h_killed;           /* when h was stopped last, or 0 when it stood or */
double  v_killed;           /* was sent a move since */
int     denied;             /* the last one was, with an ERROR */
int     got;                /* the last processing of the record gave a text */
int     texts;
double  before;
double  h_missed;           /* when h did not answer all questions, or 0 */
double  v_missed;
int     h_early;            /* LOST, and an init found it too early to ask: its puts
                            ** wait until it is asked. 0 in every other state */
int     v_early;
int     h_crossed;          /* the origin just read was not below the outer limit */
int     v_crossed;
int     crossed;
string  ainp_fifo[FIFO_SIZE];
string  scratch;

/* for single response commands <40 chars */
string  hsc_command;
string  hsc_response;


/*
 * Macros
 */
#define DEBUG_PRINT2(DEBUG_LEVEL,FMT,V1,V2)     \
    if (debug_flag >= DEBUG_LEVEL)              \
    {                                           \
        printf("(%s,%d): ",__FILE__,__LINE__);  \
        printf(FMT,V1,V2);                      \
        printf("\n");                           \
    }
#define DEBUG_PRINT3(DEBUG_LEVEL,FMT,V1,V2,V3)  \
    if (debug_flag >= DEBUG_LEVEL)              \
    {                                           \
        printf("(%s,%d): ",__FILE__,__LINE__);  \
        printf(FMT,V1,V2,V3);                   \
        printf("\n");                           \
    }
/* PUT has the asyn record process and returns when it is done. The record gave
** no text if it is in alarm, or if it is disabled, which keeps its time and its
** old text. s_ainp does not tell: a monitor of before can still come. */
#define PROCESS_HSC(PUT)                                    \
{                                                           \
    pvGet(s_answer);                                        \
    before = putTime(pvTimeStamp(s_answer));                \
    PUT;                                                    \
    pvGet(s_answer);                                        \
    got = !pvSeverity(s_answer)                             \
          && putTime(pvTimeStamp(s_answer)) != before;      \
}
/* A command that the port could not write is no alarm of the asyn record. */
#define WRITE_HSC(MODE, HSC_ID,HSC_COMMAND)             \
{                                                       \
    sprintf(hsc_command, "!%s %s",HSC_ID,HSC_COMMAND);  \
    DEBUG_PRINT1(10,"WRITE_HSC: <%s>", hsc_command);    \
    PVPUT(s_scan,  SCAN_PASSIVE);                       \
    PVPUT(s_tmod,  MODE);                               \
    PVPUTSTR(s_ieos,  IEOS);                            \
    PVPUTSTR(s_oeos,  OEOS);                            \
    PROCESS_HSC(PVPUTSTR(s_aout,  hsc_command));        \
    pvGet(s_nawt);                                      \
    written = got && !pvSeverity(s_nawt)                \
              && s_nawt >= strlen(hsc_command);         \
}
/* The one place that stops every axis: due until the port wrote it. */
#define KILL_ALL()                                      \
{                                                       \
    kill_at = upTime();                                 \
    KILL_AGAIN();                                       \
}
#define KILL_AGAIN()                                    \
{                                                       \
    WRITE_HSC(TMOD_WRITE, "ALL", HSC1_KILL_MOVEMENT);   \
    kill_due = !written;                                \
    if (written) h_killed = v_killed = timeNow();       \
    epicsThreadSleep(.1);   /* wait for record to process */    \
}
/* The axis still moves. A stop that went into a connection that had just died
** counts as written and is lost: then this axis alone is stopped again. */
#define STILL_MOVES(AXIS,ID)                                \
{                                                           \
    if (AXIS##_killed && (AXIS##_killed + KILL_TIME < timeNow() \
                          || AXIS##_killed > timeNow()))    \
    {                                                       \
        WRITE_HSC(TMOD_WRITE, ID, HSC1_KILL_MOVEMENT);      \
        if (written) AXIS##_killed = timeNow();             \
    }                                                       \
}
#define CALIBRATED()                                    \
{                                                       \
    zero_at = 0;                                        \
    PVPUT(calibrate, CALIBRATE_DONE);                   \
}
/* a new request is tried at once, and a failed one with a locate */
#define ZERO_TRIED  (zero_at == putTime(pvTimeStamp(calibrate)))
/* what goes to every axis before a position is asked or a move is sent */
#define ALL_DUE     (kill_due || calibrate)
/* neither axis answers: the idle poll tries again, and after a stop its own */
#define BOTH_LOST   (h_state == TARGET_LOST && v_state == TARGET_LOST)
/* no answer to a locate either: the next one tries again */
#define NOT_LOCATED()       \
{                           \
    ++h_silent;             \
    ++v_silent;             \
    PVPUT(locate, 0);       \
}
/* A text that is not the answer is a late one, or of the other axis: it is
** read away. After a question without an answer the next one could get that
** answer, so the axis is asked nothing more now. An ERROR is no value, and no
** answer is to come after it.
** C defect fixed: C took any text for the answer. */
#define WRITE_READ_HSC(HSC_ID, HSC_COMMAND)                                 \
{                                                                           \
    strcpy(hsc_response, "");                                               \
    denied = 0;                                                             \
    if (asking)                                                             \
    {                                                                       \
        WRITE_HSC(TMOD_WRITE_READ, HSC_ID, HSC_COMMAND);                    \
        if (!got) ++hsc_silent_reads;                                       \
        for (texts = 1; got && !isAnswer(hsc_command, s_answer); texts++)   \
        {                                                                   \
            DEBUG_PRINT2(10,"<%s> dropped %s",hsc_command,s_answer);        \
            if (isRefusal(hsc_command, s_answer)) denied = 1;               \
            got = 0;                                                        \
            if (!denied && texts < STRANGE_TEXTS)                           \
            {                                                               \
                PVPUT(s_tmod, TMOD_READ);                                   \
                PROCESS_HSC(PVPUT(s_proc, 1));                              \
            }                                                               \
        }                                                                   \
        if (got)          strcpy(hsc_response, s_answer);                   \
        else if (!denied) asking = 0;                                       \
        DEBUG_PRINT2(10,"<%s> -> <%s>",hsc_command,hsc_response);           \
    }                                                                       \
}
#define READ_HSC()                                      \
{                                                       \
    PVPUT(s_tmod,TMOD_READ);                            \
    efClear(s_ainp_mon);                                \
    PVPUT(s_proc, 1);                                   \
    for (i = 0; i <= TIMEOUT_TICKS; i++)                \
    {                                                   \
        if (efTest(s_ainp_mon))                         \
        {                                               \
            DEBUG_PRINT(10,"READ_HSC: got a message."); \
            break;                                      \
        }                                               \
        epicsThreadSleep(0.02);                         \
    }                                                   \
}
#define FIFO_PTR_CHECK(PTR)             \
{                                       \
    if ((PTR) >= FIFO_SIZE) (PTR) = 0;  \
}
/* C defect fixed: a FIFO that was full counted as empty. The oldest answer
** goes now, but never the last one of an axis: the line can have more modules
** than the FIFO has places. */
#define DROP_ANSWER()                                                       \
{                                                                           \
    h_last = v_last = -1;                                                   \
    for (i = 0; i < FIFO_SIZE; i++)                                         \
    {                                                                       \
        id[0] = 0;                                                          \
        sscanf(ainp_fifo[(ainp_fifo_write + i) % FIFO_SIZE], "%%%s", id);   \
        if (!strcmp(id, hID)) h_last = i;                                   \
        if (!strcmp(id, vID)) v_last = i;                                   \
    }                                                                       \
    for (i = 0; i == h_last || i == v_last; i++) ;                          \
    for (; i > 0; i--)                                                      \
        strcpy(ainp_fifo[(ainp_fifo_write + i) % FIFO_SIZE],                \
               ainp_fifo[(ainp_fifo_write + i - 1) % FIFO_SIZE]);           \
    ainp_fifo_write++;                                                      \
    FIFO_PTR_CHECK(ainp_fifo_write);                                        \
}
#define INPUT_TO_FIFO()                                                     \
{                                                                           \
    if (efTest(s_ainp_mon))                                                 \
    {                                                                       \
        strcpy(ainp_fifo[ainp_fifo_read++], s_ainp);                        \
        FIFO_PTR_CHECK(ainp_fifo_read);                                     \
        if (ainp_fifo_read == ainp_fifo_write) DROP_ANSWER();               \
        delta = ainp_fifo_read-ainp_fifo_write;                             \
        if (delta < 0) delta += FIFO_SIZE;                                  \
        DEBUG_PRINT2(10,"FIFO_IN: adding msg %d:\n ->'%s'",delta,s_ainp);   \
    }                                                                       \
}
#define FIFO_TO_OUTPUT(OUTPUT)                                          \
{                                                                       \
    delta = ainp_fifo_read-ainp_fifo_write;                             \
    if (delta < 0) delta += FIFO_SIZE;                                  \
    strcpy(OUTPUT, ainp_fifo[ainp_fifo_write++]);                       \
    DEBUG_PRINT2(10,"FIFO_OUT: got message %d:\n ->'%s'",delta,OUTPUT); \
    FIFO_PTR_CHECK(ainp_fifo_write);                                    \
}
/* C defect fixed: C never reported a silent controller (comm_error is
** unreachable), so error stayed 0 and a move stayed busy. */
#define REPORT_COMM_ERROR(MSG)                          \
{                                                       \
    if (error != ERROR_COMM_ERROR)                      \
    {                                                   \
        PVPUT(error, ERROR_COMM_ERROR);                 \
        PVPUTSTR(errMsg, MSG);                          \
    }                                                   \
}
/* what error shows when nothing was refused last */
#define REST_ERROR()                                            \
{                                                               \
    if (h_state == TARGET_LOST || v_state == TARGET_LOST)       \
    {                                                           \
        REPORT_COMM_ERROR("origin or limits not read");         \
    }                                                           \
    else if (error)                                             \
    {                                                           \
        PVPUT(error, NO_ERROR);                                 \
        PVPUTSTR(errMsg, "no error");                           \
    }                                                           \
}
#define S_PORT_CONFIG(BAUD,DBIT,SBIT,PRTY,FCTL) \
{                                               \
    pvGet(s_optioniv);                          \
    if( s_optioniv==SUPPORTED )                 \
    {                                           \
        PVPUT(s_baud,  BAUD);                   \
        PVPUT(s_dbit,  DBIT);                   \
        PVPUT(s_sbit,  SBIT);                   \
        PVPUT(s_prty,  PRTY);                   \
        PVPUT(s_fctl,  FCTL);                   \
    }                                           \
}
/* What the program only shows. What the controller does not tell is 0, not the
** value of a module that had the axis before. Each is asked twice, the second
** time backwards: an answer that comes twice is taken for the one after it,
** and so on, and then the two rounds agree only if all three are the same. If
** they do not, none is taken and they are asked again, as after a miss. */
#define READ_SHOWN(ID,QUESTION,VALUE)                                       \
{                                                                           \
    WRITE_READ_HSC(ID, QUESTION);                                           \
    if (sscanf(hsc_response, "%*s %*s %d", &VALUE) != 1) VALUE = 0;         \
}
#define READ_SHOWN_AGAIN(ID,QUESTION,VALUE)                                 \
{                                                                           \
    READ_SHOWN(ID, QUESTION, told);                                         \
    if (told != VALUE) asking = 0;                                          \
}
#define READ_ALL_SHOWN(ID,SD,BL,SP,SL,SB,SE,SK,SA,ST)                       \
{                                                                           \
    READ_SHOWN(ID, HSC1_RD_MOTOR_STEP_DELAY, step_delay);                   \
    READ_SHOWN(ID, HSC1_RD_GEAR_BACKLASH, backlash);                        \
    READ_SHOWN(ID, HSC1_RD_CONTROL_WORD, csw);                              \
    READ_SHOWN_AGAIN(ID, HSC1_RD_CONTROL_WORD, csw);                        \
    READ_SHOWN_AGAIN(ID, HSC1_RD_GEAR_BACKLASH, backlash);                  \
    READ_SHOWN_AGAIN(ID, HSC1_RD_MOTOR_STEP_DELAY, step_delay);             \
    if (!asking)                                                            \
    {                                                                       \
        DEBUG_PRINT1(1, "Could not read the parameters of %s", ID);         \
        step_delay = backlash = csw = 0;                                    \
    }                                                                       \
    PVPUT(SD, step_delay);                                                  \
    PVPUT(BL, backlash);                                                    \
    PVPUT(SP, (HSC1_CSW_PWRLVL & csw));                                     \
    PVPUT(SL, ((HSC1_CSW_LIMITS & csw)?1:0));                               \
    PVPUT(SB, ((HSC1_CSW_BANNER & csw)?1:0));                               \
    PVPUT(SE, ((HSC1_CSW_ECHO   & csw)?1:0));                               \
    PVPUT(SK, ((HSC1_CSW_LOCK   & csw)?1:0));                               \
    PVPUT(SA, ((HSC1_CSW_ALIAS  & csw)?1:0));                               \
    PVPUT(ST, ((HSC1_CSW_TEXT   & csw)?1:0));                               \
}

#define MIN(A,B,C)              {if ((A)<(B)) {(C)=(A);} else {(C)=(B);}}
#define MAX(A,B,C)              {if ((A)>(B)) {(C)=(A);} else {(C)=(B);}}

#define RAW_TO_DIAL(A,ORIGIN)   (((A)-(ORIGIN))/(STEPS_PER_mm) )
#define DIAL_TO_RAW(A,ORIGIN)   ((A)*(STEPS_PER_mm)+(0.5)+(ORIGIN))

#define LIMIT_TEST(LO,VAL,HI)   (((LO)<=(VAL))&&((VAL)<=(HI)))

/*
 * The targets of an axis: LOW and HIGH are its blades (l and r, b and t),
 * CENTER and GAP the same two said otherwise (h0 and width, v0 and height).
 *   x        what the record holds: the last value seen, or our own
 *   x_set    the target in force; h_state or v_state says what it is.
 *            Only this is ever sent.
 *   x_ask    a client's put that is not in the target yet, made at the time
 *            x_at; there is none while x_at is 0
 *   x_own_at the time of the record behind our last write: SHOW knows its
 *            puts until then
 *   x_old    as read back
 */
#define TARGET_LOST     (0)     /* origin or outer limit not read: no moves */
#define TARGET_STALE    (1)     /* the next position read is the target: puts wait */
#define TARGET_READ     (2)     /* as read back */
#define TARGET_ASKED    (3)     /* taken from a client, not sent */
#define TARGET_UNSENT   (4)     /* not written: sent again when the axis answers */
#define TARGET_SENT     (5)     /* sent, the end of the move not seen */
#define TARGET_BESIDE   (6)     /* sent, and one position beside it was read */

/* a move is to be sent, and nothing is due before it */
#define SEND_DUE(AXIS)                                                      \
    ((AXIS##_state == TARGET_ASKED                                          \
      || (AXIS##_state == TARGET_UNSENT && !AXIS##_silent))                 \
     && !ALL_DUE && ainp_fifo_read == ainp_fifo_write)

#define PUT_SEEN(LOW,HIGH,CENTER,GAP)                       \
    (efTest(LOW##_event_mon) || efTest(HIGH##_event_mon)    \
     || efTest(CENTER##_event_mon) || efTest(GAP##_event_mon))
#define WAITS(LOW,HIGH,CENTER,GAP)                          \
    (LOW##_at || HIGH##_at || CENTER##_at || GAP##_at)
#define ASKED(AXIS,LOW,HIGH,CENTER,GAP)                     \
    (PUT_SEEN(LOW,HIGH,CENTER,GAP) || AXIS##_again          \
     || WAITS(LOW,HIGH,CENTER,GAP))

/* the next answer of the axis says what its target is */
#define ANSWER_DUE(AXIS)    \
    (AXIS##_state == TARGET_STALE || AXIS##_state == TARGET_BESIDE)

/* no put is taken yet: the target is to come, or the limits */
#define PUTS_WAIT(AXIS)     (AXIS##_state == TARGET_STALE || AXIS##_early)

/* also set by a release and by our own putting back: idle looks */
#define STOP_SEEN       efTest(stop_mon)

#define FIRST(VAR)                                                            \
{                                                                             \
    pvGet(VAR,SYNC);                                                          \
    VAR##_set = VAR##_old = VAR;                                              \
}
#define KEEP(VAR)                                                             \
{                                                                             \
    VAR##_ask = VAR;                                                          \
    VAR##_at = putTime(pvTimeStamp(VAR));                                     \
}
/* A monitor of a target is a put if the value is another than the one that
** the target variable has from before: a change of alarm alone, as at the first
** processing, posts too. Our own writes are taken out of the queue in SHOW. */
#define NEWS(VAR)                                                             \
{                                                                             \
    if (VAR != shown) KEEP(VAR);                                              \
    shown = VAR;                                                              \
}
#define PUTS(VAR)                                                             \
{                                                                             \
    shown = VAR;                                                              \
    while (pvGetQ(VAR)) NEWS(VAR);                                            \
}
/* made after the last stop or calibration, or the clock was set back since */
#define SINCE_VOID(AT)  ((AT) > voided || voided > timeNow())
/* Each processing of a target posts its event. An event alone is a put of the
** value that the record held, or no put at all (SCAN, FLNK, PP link): the two
** look the same. It counts as in C, where the record differs from what was
** read back. One that shows the target in force asks for all of that again;
** another one must not overrule a put that waits (A and B: the targets that
** VAR would change). When a put of VAR waits, the time says if it is one that
** SHOW knows, or one more. Another value in the record comes as a monitor yet,
** with its own event, and counts then. One of before the last stop is void.
** Our own load disables the event. */
#define TAKE(AXIS,VAR,A,B)                                                    \
{                                                                             \
    if (efTestAndClear(VAR##_event_mon))                                      \
    {                                                                         \
        PUTS(VAR);                                                            \
        if (pvStatus(VAR##_event) != pvStatDISABLE)                           \
        {                                                                     \
            pvGet(VAR,SYNC);                                                  \
            if (VAR == shown && (VAR##_at                                     \
                ? putTime(pvTimeStamp(VAR)) != VAR##_own_at                   \
                : VAR != VAR##_old && SINCE_VOID(putTime(pvTimeStamp(VAR))))) \
            {                                                                 \
                if (VAR == VAR##_set && VAR != VAR##_old)                     \
                    AXIS##_again = putTime(pvTimeStamp(VAR));                 \
                if ((VAR != VAR##_set || VAR##_at) && !A##_at && !B##_at)     \
                    KEEP(VAR);                                                \
            }                                                                 \
            VAR = shown;    /* a put since PUTS is still in the queue */      \
        }                                                                     \
    }                                                                         \
}
#define TAKE_EACH(AXIS,LOW,HIGH,CENTER,GAP)                                   \
{                                                                             \
    TAKE(AXIS,LOW,CENTER,GAP);                                                \
    TAKE(AXIS,HIGH,CENTER,GAP);                                               \
    TAKE(AXIS,CENTER,LOW,HIGH);                                               \
    TAKE(AXIS,GAP,LOW,HIGH);                                                  \
}
#define TAKE_PUTS(VAR)  { if (efTest(VAR##_event_mon)) PUTS(VAR); }
/* A put that an earlier round did not see is taken before a later one of
** another target. */
#define TAKE_ALL(AXIS,LOW,HIGH,CENTER,GAP)                                    \
{                                                                             \
    while (PUT_SEEN(LOW,HIGH,CENTER,GAP) && !STOP_SEEN)                       \
    {                                                                         \
        TAKE_PUTS(LOW);                                                       \
        TAKE_PUTS(HIGH);                                                      \
        TAKE_PUTS(CENTER);                                                    \
        TAKE_PUTS(GAP);                                                       \
        TAKE_EACH(AXIS,LOW,HIGH,CENTER,GAP);                                  \
    }                                                                         \
}
#define DROP(VAR)                                                             \
{                                                                             \
    efClear(VAR##_event_mon);                                                 \
    while (pvGetQ(VAR)) {}                                                    \
    VAR##_at = 0;                                                             \
}
#define DROP_ALL(AXIS,LOW,HIGH,CENTER,GAP)  \
{                                       \
    AXIS##_again = 0;                   \
    DROP(LOW);                          \
    DROP(HIGH);                         \
    DROP(CENTER);                       \
    DROP(GAP);                          \
}
/* What the record makes of a value: it limits it to DRVL..DRVH, if there are
** such limits. */
#define CUT(VAR,PLACE)                                                  \
{                                                                       \
    pvGet(VAR##_drvh,SYNC);                                             \
    pvGet(VAR##_drvl,SYNC);                                             \
    cut = PLACE;                                                        \
    if (VAR##_drvh > VAR##_drvl)                                        \
    {                                                                   \
        MIN(cut, VAR##_drvh, cut);                                      \
        MAX(cut, VAR##_drvl, cut);                                      \
    }                                                                   \
}
#define SHOW_TICKS      (100)
/* Put the target in force into its record, unless a client's put is there. It
** is written only if that changes what the record shows: then it comes back as
** a monitor, and is waited for here. A client can put the same value just then:
** ours is the last one of that value made before the time of load_x, which is
** taken after its outputs. If the last processing of the record left no
** monitor, it was of the value that the record held: a client's put just before
** our write, and the monitor is that put's, or just after it. A mere processing
** counts as one too, as in TAKE. */
#define SHOW(VAR)                                                       \
{                                                                       \
    if (!VAR##_at) PUTS(VAR);                                           \
    if (!VAR##_at && VAR != VAR##_set)                                  \
    {                                                                   \
        CUT(VAR, VAR##_set);                                            \
        if (VAR != cut)                                                 \
        {                                                               \
            shown = VAR;                                                \
            PVPUT(load_##VAR, cut);                                     \
            pvGet(load_##VAR,SYNC);                                     \
            wrote = putTime(pvTimeStamp(load_##VAR));                   \
            pvGet(VAR,SYNC);                                            \
            VAR##_own_at = putTime(pvTimeStamp(VAR));                   \
            ours = 0;                                                   \
            seen = 0;                                                   \
            for (i = 0; !seen && i < SHOW_TICKS; i++)                   \
            {                                                           \
                while (pvGetQ(VAR))                                     \
                {                                                       \
                    made = putTime(pvTimeStamp(VAR));                   \
                    if (VAR == cut && (!ours || made <= wrote))         \
                    {                                                   \
                        ours = made;                                    \
                        shown = cut;                                    \
                    }                                                   \
                    else NEWS(VAR);                                     \
                    if (made >= VAR##_own_at) seen = 1;                 \
                }                                                       \
                if (!seen) epicsThreadSleep(0.002);                     \
            }                                                           \
            VAR = shown;                                                \
            if (!seen && !ours) VAR = cut;  /* MDEL held it back */     \
            else if (!seen && VAR == cut)                               \
            {                                                           \
                VAR##_ask = cut;                                        \
                VAR##_at = VAR##_own_at <= wrote ? ours : VAR##_own_at; \
            }                                                           \
        }                                                               \
    }                                                                   \
}
#define SHOW_ALL(LOW,HIGH,CENTER,GAP)   \
{                                       \
    SHOW(LOW);                          \
    SHOW(HIGH);                         \
    SHOW(CENTER);                       \
    SHOW(GAP);                          \
}
/* Every end of a move ends here, once the targets show it. A put that waits
** keeps the busy record for its own move. */
#define BUSY_OFF(AXIS,LOW,HIGH,CENTER,GAP)                              \
{                                                                       \
    if (!ASKED(AXIS,LOW,HIGH,CENTER,GAP)) PVPUT(AXIS##_BusyOff, 0);     \
}
/* A move is sent to what the records take, but a blade that stands past its
** limit stays. */
#define ORDER(VAR,PLACE)                                                    \
{                                                                           \
    if (VAR##_set != PLACE) { CUT(VAR, PLACE);  VAR##_set = cut; }          \
}
/* The one place that changes the state of an axis' targets. READ takes them
** from what was read, ASKED from pos_ag, pos_bg, center and gap. The axis is
** busy from ASKED until a position is READ or it is LOST. */
#define ENTER(AXIS,STATE,LOW,HIGH,CENTER,GAP)                               \
{                                                                           \
    was = AXIS##_state;                                                     \
    AXIS##_state = STATE;                                                   \
    if (AXIS##_state == TARGET_READ)                                        \
    {                                                                       \
        LOW##_set = LOW##_old;                                              \
        HIGH##_set = HIGH##_old;                                            \
        CENTER##_set = CENTER##_old;                                        \
        GAP##_set = GAP##_old;                                              \
        SHOW_ALL(LOW,HIGH,CENTER,GAP);                                      \
    }                                                                       \
    if (AXIS##_state == TARGET_ASKED)                                       \
    {                                                                       \
        ORDER(LOW, pos_ag);                                                 \
        ORDER(HIGH, pos_bg);                                                \
        ORDER(CENTER, center);                                              \
        ORDER(GAP, gap);                                                    \
        /* The move before may have ended after this put raised it.         \
        ** Not SYNC: that waits for the busy record to go off. */           \
        AXIS##_BusyOn = 1;                                                  \
        pvPut(AXIS##_BusyOn);                                               \
    }                                                                       \
    if (AXIS##_state == TARGET_LOST                                         \
    || (AXIS##_state == TARGET_READ && was != TARGET_READ))                 \
        BUSY_OFF(AXIS,LOW,HIGH,CENTER,GAP);                                 \
}
/* the controller does not answer for this axis any more */
#define LOSE(AXIS,AXIS_BUSY,LOW,HIGH,CENTER,GAP)        \
{                                                       \
    AXIS##_silent = 0;                                  \
    REPORT_COMM_ERROR("communications error");          \
    PVPUT(AXIS_BUSY, MOTOR_IDLE);                       \
    ENTER(AXIS,TARGET_LOST,LOW,HIGH,CENTER,GAP);        \
}
/* Killed or calibrated at the time "voided": what was read or sent, and what
** was asked until then, is void. A later put waits for the next position. One
** that is dated in the future was made before the clock was set back. */
#define IS_VOID(AT) ((AT) <= voided || (AT) > timeNow())
#define VOID(AT)    { if (IS_VOID(AT)) AT = 0; }
#define VOID_EACH(AXIS,LOW,HIGH,CENTER,GAP)         \
{                                                   \
    VOID(LOW##_at);                                 \
    VOID(HIGH##_at);                                \
    VOID(CENTER##_at);                              \
    VOID(GAP##_at);                                 \
    VOID(AXIS##_again);                             \
}
#define VOID_ORDERS(AXIS,LOW,HIGH,CENTER,GAP)       \
{                                                   \
    if (AXIS##_state != TARGET_LOST || AXIS##_early) \
    {                                               \
        PUTS(LOW);                                  \
        PUTS(HIGH);                                 \
        PUTS(CENTER);                               \
        PUTS(GAP);                                  \
        VOID_EACH(AXIS,LOW,HIGH,CENTER,GAP);        \
        /* the same put again after it is an event alone */ \
        TAKE_EACH(AXIS,LOW,HIGH,CENTER,GAP);        \
        VOID_EACH(AXIS,LOW,HIGH,CENTER,GAP);        \
        ENTER(AXIS,(AXIS##_early ? TARGET_LOST : TARGET_STALE),LOW,HIGH,CENTER,GAP);\
    }                                               \
}
/* A position was read: the axis stands, and the position is the target unless
** one waits to be sent. One beside the target of a move can be of before the
** move, or the move is over (command lost, killed at the front panel): it goes
** on until the next answer says. One beside a target that was asked again since
** it was void, or since the last answer, has it sent again, with the puts that
** wait. */
#define TARGETS_READ(AXIS,AXIS_BUSY,LOW,HIGH,CENTER,GAP)            \
{                                                                   \
    if ((AXIS##_state == TARGET_SENT                                \
         || (ANSWER_DUE(AXIS) && AXIS##_again))                     \
    &&  !arrived)                                                   \
        ENTER(AXIS,TARGET_BESIDE,LOW,HIGH,CENTER,GAP)               \
    else if (AXIS##_state != TARGET_UNSENT)                         \
    {                                                               \
        PVPUT(AXIS_BUSY, MOTOR_IDLE);                               \
        if (AXIS##_state != TARGET_LOST                             \
        &&  AXIS##_state != TARGET_ASKED)                           \
            ENTER(AXIS,TARGET_READ,LOW,HIGH,CENTER,GAP);            \
    }                                                               \
}
#define EARLIER(A,B)    (((A) > 0) && (((B) == 0) || ((A) < (B))) ? (A) : (B))
#define OBEY(VAR,PLACE,FOLLOW)                              \
{                                                           \
    if (VAR##_at == first)                                  \
    {                                                       \
        VAR##_at = 0;                                       \
        if (PLACE != VAR##_ask)                             \
        {                                                   \
            PLACE = VAR##_ask;                              \
            FOLLOW                                          \
        }                                                   \
    }                                                       \
}
#define SLIT_FOLLOWS    center = (pos_bg - pos_ag) / 2;  gap = pos_bg + pos_ag;
#define BLADES_FOLLOW   pos_ag = gap / 2 - center;  pos_bg = gap / 2 + center;
/* Take the puts of an axis in the order of their times: all four targets
** change, or none does. A put of the target in force asks for nothing, unless
** the move to it may be over. */
#define TAKE_ORDER(AXIS,LOW,HIGH,CENTER,GAP,NAME)                           \
{                                                                           \
    TAKE_ALL(AXIS,LOW,HIGH,CENTER,GAP);                                     \
    pos_ag = LOW##_set;                                                     \
    pos_bg = HIGH##_set;                                                    \
    center = CENTER##_set;                                                  \
    gap = GAP##_set;                                                        \
    first = 0;                                                              \
    if (!STOP_SEEN)                                                         \
    {                                                                       \
        first = AXIS##_again;                                               \
        AXIS##_again = 0;                                                   \
        while (WAITS(LOW,HIGH,CENTER,GAP))                                  \
        {                                                                   \
            first = EARLIER(LOW##_at, HIGH##_at);                           \
            first = EARLIER(first, CENTER##_at);                            \
            first = EARLIER(first, GAP##_at);                               \
            OBEY(LOW, pos_ag, SLIT_FOLLOWS);                                \
            OBEY(HIGH, pos_bg, SLIT_FOLLOWS);                               \
            OBEY(CENTER, center, BLADES_FOLLOW);                            \
            OBEY(GAP, gap, BLADES_FOLLOW);                                  \
        }                                                                   \
    }                                                                       \
    if (pos_ag != LOW##_set || pos_bg != HIGH##_set                         \
    ||  center != CENTER##_set || gap != GAP##_set                          \
    ||  (first && AXIS##_state == TARGET_BESIDE))                           \
    {                                                                       \
        if (AXIS##_state == TARGET_LOST)                                    \
        {                                                                   \
            refused = ERROR_COMM_ERROR;                                     \
            PVPUTSTR(errMsg, NAME " origin or limits not read");            \
            /* puts that go on keep idle from its own poll */               \
            PVPUT(locate, 1);                                               \
        }                                                                   \
        else if (LIMIT_TEST(LOW##_lo, pos_ag, LOW##_hi)                     \
             &&  LIMIT_TEST(HIGH##_lo, pos_bg, HIGH##_hi)                   \
             &&  LIMIT_TEST(CENTER##_lo, center, CENTER##_hi)               \
             &&  LIMIT_TEST(GAP##_lo, gap, GAP##_hi))                       \
        {                                                                   \
            ENTER(AXIS,TARGET_ASKED,LOW,HIGH,CENTER,GAP);                   \
        }                                                                   \
        else                                                                \
        {                                                                   \
            refused = ERROR_SOFT_LIMITS;                                    \
            PVPUTSTR(errMsg, NAME " soft limits exceeded");                 \
        }                                                                   \
        if (refused) { PVPUT(error, refused); } else { REST_ERROR(); }      \
    }                                                                       \
    SHOW_ALL(LOW,HIGH,CENTER,GAP);                                          \
    if (AXIS##_state < TARGET_ASKED)                                        \
        BUSY_OFF(AXIS,LOW,HIGH,CENTER,GAP);                                 \
}
/* Send pos_ag and pos_bg in raw (motor) coordinates, unless a stop came. If the
** port did not write the move, or the kill before it, both are sent again. */
#define SEND_MOVE(AXIS,ID,ORIGIN,LOW,HIGH,CENTER,GAP)       \
{                                                           \
    if (!STOP_SEEN)                                         \
    {                                                       \
        if (written)                                        \
        {                                                   \
            pos_a = DIAL_TO_RAW(pos_ag, ORIGIN);            \
            pos_b = DIAL_TO_RAW(pos_bg, ORIGIN);            \
            sprintf(scratch, "M %d %d", pos_a, pos_b);      \
            WRITE_HSC(TMOD_WRITE, ID, scratch);             \
        }                                                   \
        if (written)                                        \
        {                                                   \
            AXIS##_killed = 0;                              \
            ENTER(AXIS,TARGET_SENT,LOW,HIGH,CENTER,GAP);    \
        }                                                   \
        else                                                \
        {                                                   \
            ++AXIS##_silent;                                \
            ENTER(AXIS,TARGET_UNSENT,LOW,HIGH,CENTER,GAP);  \
            PVPUT(locate, 1);                               \
        }                                                   \
    }                                                       \
}
/* Not all questions to the axis were answered, and it is time to ask again: not
** before, for a client's init either. */
#define RETRY_DUE(AXIS)                                     \
    ((AXIS##_state == TARGET_LOST || AXIS##_missed)         \
     && (AXIS##_missed + LATE_ANSWER < timeNow()            \
         || AXIS##_missed > timeNow()))
/* An answer that did not come may still come, in front of that to the next
** question, and the answers to R 1, 2, 5, 6 and 7 look alike: then each value
** would be that of the question before. So one more is asked first, and all is
** read away until nothing comes. An ERROR may be a late one too. */
#define EMPTY_LINE(AXIS,ID)                                                 \
{                                                                           \
    if (AXIS##_missed)                                                      \
    {                                                                       \
        WRITE_READ_HSC(ID, HSC1_RD_OUTER_MOTION_LIMIT);                     \
        if (denied) got = 1;                                                \
        for (texts = 1; got && texts < STRANGE_TEXTS; texts++)              \
        {                                                                   \
            PVPUT(s_tmod, TMOD_READ);                                       \
            PROCESS_HSC(PVPUT(s_proc, 1));                                  \
        }                                                                   \
        if (got) asking = 0;                                                \
    }                                                                       \
}
/* Read the outer limit and the origin of an axis. Without both neither its
** position nor its limits are known, and neither changes. An answer that comes
** later than EMPTY_LINE waits, or twice, is taken for the one after it. So the
** outer limit is asked again after the origin, and has to be the same, and the
** origin has to be below it. A controller set up otherwise has a slit that
** cannot open. */
#define READ_LIMITS(AXIS,NAME,ID,OUTER,ORIGIN,LOW,HIGH,CENTER,GAP)          \
{                                                                           \
    count = 0;                                                              \
    WRITE_READ_HSC(ID, HSC1_RD_OUTER_MOTION_LIMIT);                         \
    if (sscanf(hsc_response, "%*s %*s %d", &pos_b) == 1) ++count;           \
    WRITE_READ_HSC(ID, HSC1_RD_ORIGIN_POSITION);                            \
    if (sscanf(hsc_response, "%*s %*s %d", &pos_a) == 1) ++count;           \
    if (count == 2)                                                         \
    {                                                                       \
        WRITE_READ_HSC(ID, HSC1_RD_OUTER_MOTION_LIMIT);                     \
        if (sscanf(hsc_response, "%*s %*s %d", &texts) != 1 || texts != pos_b) count = 0; \
    }                                                                       \
    crossed = (count == 2 && pos_a >= pos_b);                               \
    if (crossed && (!error || error == ERROR_COMM_ERROR))                   \
    {                                                                       \
        sprintf(scratch, NAME " origin %d >= outer limit %d", pos_a, pos_b); \
        PVPUT(error, ERROR_COMM_ERROR);                                     \
        PVPUTSTR(errMsg, scratch);                                          \
    }                                                                       \
    else if (AXIS##_crossed && error == ERROR_COMM_ERROR)                   \
    {                                                                       \
        PVPUTSTR(errMsg, "origin or limits not read");                      \
    }                                                                       \
    AXIS##_crossed = crossed;                                               \
    if (count == 2 && !crossed)                                             \
    {                                                                       \
        PVPUT(OUTER, pos_b);                                                \
        PVPUT(ORIGIN, pos_a);                                               \
        pos_ag = RAW_TO_DIAL(0, ORIGIN);                                    \
        pos_bg = RAW_TO_DIAL(OUTER, ORIGIN);                                \
        PVPUT(LOW##_lo, pos_ag);                                            \
        PVPUT(LOW##_hi, pos_bg);                                            \
        PVPUT(HIGH##_lo, pos_ag);                                           \
        PVPUT(HIGH##_hi, pos_bg);                                           \
        /* The absolute limits of gap and center. The actual ones also      \
        ** depend on the blades, whose own limits trap these cases. */      \
        MAX(pos_ag, 0.0, dScratch);                                         \
        PVPUT(GAP##_lo, dScratch);                                          \
        PVPUT(GAP##_hi, pos_bg + pos_bg);                                   \
        PVPUT(CENTER##_hi, (pos_bg - pos_ag)/2);                            \
        PVPUT(CENTER##_lo, (pos_ag - pos_bg)/2);                            \
        ENTER(AXIS,TARGET_STALE,LOW,HIGH,CENTER,GAP);                       \
    }                                                                       \
    else                                                                    \
    {                                                                       \
        asking = 0;                                                         \
        DEBUG_PRINT1(5, "Could not read outer limit and origin of %s", ID); \
    }                                                                       \
}


/* 
 * slit state:  xiahsc
 */
ss xiahsc {

  state startup {
    when () {
      /* C defect fixed: C never assigned SNLtaskName, which the
      ** DEBUG_PRINT/DEBUG_PRINT1 header prints with %s. */
      SNLtaskName = macValueGet("name");
      PVPUT(init, 1);		/* need to initialize */
      init_delay = 1.0;		/* time to delay before re-init */
      /*
       * users have requested some mention of the associated serial port name
       * for the future:  Can use change the serial port via this PV?
       */
      strcpy (port, macValueGet("S"));
      pvPut(port);

      strcpy (hscErrors[0],  "Missing Command");
      strcpy (hscErrors[1],  "Unrecognized Command");
      strcpy (hscErrors[2],  "Input Buffer Overflow");
      strcpy (hscErrors[3],  "No new Alias Given");
      strcpy (hscErrors[4],  "Alias too long");
      strcpy (hscErrors[5],  "Invalid Field Parameter");
      strcpy (hscErrors[6],  "Value Out of Range");
      strcpy (hscErrors[7],  "Parameter is read-only");
      strcpy (hscErrors[8],  "Invalid/Missing Argument");
      strcpy (hscErrors[9],  "No Movement Required");
      strcpy (hscErrors[10], "Uncalibrated: no motion allowed");
      strcpy (hscErrors[11], "Motion out of range");
      strcpy (hscErrors[12], "Invalid/missing direction character");
      strcpy (hscErrors[13], "Invalid Motor Specified");

      pvGet (hID,SYNC);
      pvGet (vID,SYNC);

      FIRST(l);  FIRST(r);  FIRST(h0);  FIRST(width);
      FIRST(b);  FIRST(t);  FIRST(v0);  FIRST(height);

      PVPUT(enable,       1);
      PVPUT(s_tmot,    .250); /* seconds (generic serial used milliseconds) */
      /* last: they wait for a serial record that is away */
      pvGet (s_ainp);
      pvGet (s_aout);

    } state init
  }

  /* 
   */
  state disable { 
    when (enable) { 
      init_delay = 1.0;
      PVPUT(init, 1);
    } state init
  }

  /* C's comm_error state is left out: nothing enters it since optics
  ** b414555, and rs reports faults with REPORT_COMM_ERROR(). */

 /*  */
  state init {
    when (!enable) {} state disable
    when ((efTest (hID_mon) || efTest (vID_mon))) {
      /*
       * configure the serial port parameters
       * users have requested some mention of the associated serial port name
       * reset it here in case some curious user changed it
       */
      strcpy (port, macValueGet("S"));
      pvPut(port);
      /*
       * make a quick check after user has changed an ID
       */
      init_delay = 0;
      init = 1;
      efClear (hID_mon); 
      efClear (vID_mon); 
      efClear (hOrient_mon);
      efClear (vOrient_mon);
    } state init
    when (init && delay(init_delay)) { 
      if (kill_due) KILL_AGAIN();
      /*
       * verify that the ID strings look OK
       */
      error = 0;
      if (!strcmp (hID, vID)) { 
        PVPUTSTR(errMsg, "H & V IDs must be different");
        error++;
      }

      if (sscanf (hID, "XIAHSC-%c-%d%s", &myChar, &numWords, scratch) != 2) { 
        if (sscanf (hID, "%c-%d%s", &myChar, &numWords, scratch) != 2) { 
          if (sscanf (hID, "%c%d%s", &myChar, &numWords, scratch) != 2) { 
            PVPUTSTR(errMsg, "H ID not a valid HSC ID");
            error++;
          }
        }
      }
      if (sscanf (vID, "XIAHSC-%c-%d%s", &myChar, &numWords, scratch) != 2) { 
        if (sscanf (vID, "%c-%d%s", &myChar, &numWords, scratch) != 2) { 
          if (sscanf (vID, "%c%d%s", &myChar, &numWords, scratch) != 2) {
            PVPUTSTR(errMsg, "V ID not a valid HSC ID");
            error++;
          }
        }
      }
      if (!strlen (hID)) { 
        PVPUTSTR(errMsg, "define H ID string");
        error++;
      }
      if (!strlen (vID)) { 
        PVPUTSTR(errMsg, "define V ID string");
        error++;
      }
      /*
       * could also try to use each ID string
       */
      if (error) { 
        PVPUT(error, ERROR_BAD_ID);
      } else { 
        PVPUT(init, 0);
        PVPUTSTR(errMsg, "no error");
      }
      pvPut(error);
      efClear (hID_mon); 
      efClear (vID_mon); 
      /* recheck every 30 seconds for appropriate ID strings */
      init_delay = error ? 30 : 0;	/* a client can put init again at once */
    } state init
    when (!init && delay(0.1)) {
      /* here: the get of S_PORT_CONFIG waits for a serial record that is away */
      efClear (hOrient_mon);
      efClear (vOrient_mon);

      PVPUT(hBusy,   MOTOR_IDLE);
      PVPUT(vBusy,   MOTOR_IDLE);
      PVPUT(error,   NO_ERROR);
      /*
       * serial port configuration
       */
      S_PORT_CONFIG(BAUD_9600, DBIT_8, SBIT_1, PRTY_NONE, FCTL_NONE);
      /*
       * asyn record configuration
       */
      PVPUTSTR(s_ieos, IEOS);	/* input delimiter is <LF> */
      PVPUT(s_ifmt,  0);	/* ASCII input format */
      PVPUT(s_nrrd,  0);	/* number of characters to read */
      PVPUTSTR(s_oeos, OEOS);	/* output delim is <CR> */
      PVPUT(s_ofmt, 0);	/* ASCII output format */
      PVPUT(s_tmod,  0);	/* write/read transfer mode */
      PVPUT(s_scan,  SCAN_PASSIVE);	/* serial port is idle */
      PVPUT(s_tmot, .250);	/* timeout in 1/4 second */

      efClear (s_ainp_mon);	/* watch serial record process */

      PVPUT(stop, STOP_IDLE);	/* presume the motors are stopped */
      while (pvGetQ(stop)) {}

      h_silent = v_silent = 0;
      DROP_ALL(h, l, r, h0, width);
      DROP_ALL(v, b, t, v0, height);
      ENTER(h, TARGET_LOST, l, r, h0, width);
      ENTER(v, TARGET_LOST, b, t, v0, height);
      CALIBRATED();	/* don't reset pos. to zero */

      /*
       * Now, everything is initialized
       * stop all the motors and ask where are we
       */
      KILL_ALL();
      WRITE_HSC (TMOD_WRITE, "ALL", HSC1_POSITION_INQUIRY);
      epicsThreadSleep(.1);	/* wait for record to process */
      ainp_fifo_read = 0;	/* next FIFO position to store input */
      ainp_fifo_write = 0;	/* next FIFO position to process */
      while (!s_sevr) {		/* read until no more input data */
        READ_HSC();		/* process generic serial port */
        INPUT_TO_FIFO();	/* put input string into FIFO */
      }
    } state init_limits
  }

  state init_limits {
    when () {
      /* should check the response for (in order):
         	timeout
         	proper controller ID
         	proper response length
         What to do when each of these fails?
       */
      hsc_silent_reads = 0;
      /* The program works without the parameters it only shows: they are read
      ** after the limits, and one without an answer is no error. */
      if (RETRY_DUE(h)) {
        asking = 1;
        EMPTY_LINE(h, hID);
        if (h_state == TARGET_LOST) {
          READ_LIMITS(h, "H", hID, hOuterLimit, hOrigin, l, r, h0, width);
        }
        READ_ALL_SHOWN(hID, hStepDelay, hGearBacklash,
                       hStPwr, hStLmts, hStBan, hStEcho, hStLock, hStAlias, hStText);
        h_missed = (asking && h_state != TARGET_LOST) ? 0 : timeNow();
        h_early = 0;
      } else {
        h_early = (h_state == TARGET_LOST);
      }
      if (RETRY_DUE(v)) {
        asking = 1;
        EMPTY_LINE(v, vID);
        if (v_state == TARGET_LOST) {
          READ_LIMITS(v, "V", vID, vOuterLimit, vOrigin, b, t, v0, height);
        }
        READ_ALL_SHOWN(vID, vStepDelay, vGearBacklash,
                       vStPwr, vStLmts, vStBan, vStEcho, vStLock, vStAlias, vStText);
        v_missed = (asking && v_state != TARGET_LOST) ? 0 : timeNow();
        v_early = 0;
      } else {
        v_early = (v_state == TARGET_LOST);
      }

      if (h_state == TARGET_LOST || v_state == TARGET_LOST) {
        if (hsc_silent_reads) REPORT_COMM_ERROR("communications error");
        REST_ERROR();
      }
      PVPUT(locate, 1);  /* update the positions from the controller */

    } state idle
  }

/* 
 */
  state idle {

    /*
     * user can disable this program
     */
    when (!enable) { } state disable

    /*
     * user can re-initialize this program
     */
    when (efTest (hID_mon)     || efTest (vID_mon)
    ||    efTest (hOrient_mon) || efTest (vOrient_mon)) {
      /* init may wait for a good ID, and takes no stop */
      KILL_ALL();
      PVPUT(hBusy, MOTOR_IDLE);  PVPUT(h_BusyOff, 0);
      PVPUT(vBusy, MOTOR_IDLE);  PVPUT(v_BusyOff, 0);
      /* a late answer to the old ID is none to the new one */
      if (efTest (hID_mon)) h_missed = 0;
      if (efTest (vID_mon)) v_missed = 0;
    } state init
    when (init) {
      init_delay = 1; PVPUT(init, 1); PVPUT(h_BusyOff, 0);  PVPUT(v_BusyOff, 0);
    } state init

    /*
     * user can stop the motors
     */
    when (STOP_SEEN) { 
      count = 0;
      while (pvGetQ(stop)) {
        if (stop) { ++count;  voided = putTime(pvTimeStamp(stop)); }
      }
      if (count) {
        /* a 1 put over a 1 is a stop too, and only the record's time shows it */
        pvGet(stop,SYNC);
        if (stop) voided = putTime(pvTimeStamp(stop));
        /* back at once: only a change of stop is seen, and each counts */
        PVPUT(stop, STOP_IDLE);
        /* nothing asked before the stop is sent after it */
        VOID_ORDERS(h, l, r, h0, width);
        VOID_ORDERS(v, b, t, v0, height);
        if (calibrate) {
          pvGet(calibrate,SYNC);	/* a second one over a 1 posts nothing */
          if (IS_VOID(putTime(pvTimeStamp(calibrate)))) CALIBRATED();
        }
        KILL_ALL();
        ainp_fifo_read = ainp_fifo_write = 0;	/* positions before the stop */
        PVPUT(locate, 1);
      }
    } state idle

    /*
     * process the input data: before all that a client can ask again and again,
     * or the answers fill the FIFO
     */
    when (ainp_fifo_read != ainp_fifo_write) { 
      FIFO_TO_OUTPUT(scratch);
      id[0] = word1[0] = word2[0] = word3[0] = word4[0] = 
        word5[0] = word6[0] = 0;
      numWords = sscanf (scratch, "%s %s %s %s %s %s", 
          word1, word2, word3, word4, word5, word6);
      hasID = sscanf (word1, "%%%s", id);
      if (debug_flag >= 5 && (numWords>0)) {
        printf("xia_slit:fifo_read: (%d words)...\n'%s'\n", numWords, scratch);
      }
    } state process_response

    /* no move runs that long: neither sent nor looked after any more */
    when (KILL_OPEN && kill_at + MOVE_TIMEOUT < upTime()) {
      kill_due = h_killed = v_killed = 0;
    } state idle

    when (kill_due && (locate || (calibrate && !ZERO_TRIED))) {
      if (calibrate) zero_at = putTime(pvTimeStamp(calibrate));
      KILL_AGAIN();
      if (kill_due) {
        NOT_LOCATED();
      } else {
        zero_at = 0;
      }
    } state idle

    /* where the blades are when the controller is back, nobody can say */
    when (calibrate && ZERO_TRIED && BOTH_LOST) {
      CALIBRATED();
      REPORT_COMM_ERROR("communications error");
    } state idle

    when (calibrate && !kill_due && (locate || !ZERO_TRIED)) {
      /*
       * user requested a device calibration
       * ASSUME the user has closed the slits down
       * all the way.
       */
      zero_at = putTime(pvTimeStamp(calibrate)); /* a client may take it back */
      WRITE_HSC(TMOD_WRITE, "ALL", HSC1_CALIBRATE_IMMEDIATE)  
      epicsThreadSleep(.1);		/* wait for record to process */
      if (!written) {
        NOT_LOCATED();
      } else {
        ainp_fifo_read = ainp_fifo_write = 0;
        voided = zero_at;
        /* one asked meanwhile is done too, and only the record's time shows it */
        pvGet(calibrate,SYNC);
        if (calibrate) voided = putTime(pvTimeStamp(calibrate));
        CALIBRATED();	/* OK, we're done here */
        /* what was asked before is in the old coordinates */
        VOID_ORDERS(h, l, r, h0, width);
        VOID_ORDERS(v, b, t, v0, height);
        PVPUT(locate, 1);	/* update with new controller positions */
      }
    } state idle

    /*
     * target value has changed
     */
    when (!calibrate	/* one still owed voids what is taken before it */
    &&    ((ASKED(h, l, r, h0, width) && !PUTS_WAIT(h))
    ||     (ASKED(v, b, t, v0, height) && !PUTS_WAIT(v)))) {
      DEBUG_PRINT(2,"efTest() -> premove");
    } state premove

    /*
     * send a MOVE command to HSC
     */
    when (SEND_DUE(h)) {
      written = 1;
      if (hBusy) { 		/* allow an active move to be interrupted */
        DEBUG_PRINT(2,"H target asked and hBusy");
        WRITE_HSC (TMOD_WRITE, hID, HSC1_KILL_MOVEMENT);
        epicsThreadSleep(.5);		/* wait for it to happen */
      } else {
        PVPUT(hBusy, MOTOR_BUSY);	/* tell the world we are busy */
      }
      if (hOrient == ORIENT_LEFT_RIGHT) { 
        pos_ag = l_set;  pos_bg = r_set;
      } else { 
        pos_ag = r_set;  pos_bg = l_set;
      }
      while (!s_sevr) {		/* read until no more input data */
        READ_HSC();		/* process generic serial port */
        /* discard possibly outdated messages involving hID */
        id[0] = 0;
        sscanf(s_ainp, "%%%s", id);
        if (!strcmp(id, hID)) {
          DEBUG_PRINT2(2,"discarding hID message '%s' id='%s'\n", s_tinp, id);
        } else {
          INPUT_TO_FIFO();
        }
      }
      SEND_MOVE(h, hID, hOrigin, l, r, h0, width);
    } state idle

    when (SEND_DUE(v)) {
      written = 1;
      if (vBusy) {  		/* allow an active move to be interrupted */
        WRITE_HSC (TMOD_WRITE, vID, HSC1_KILL_MOVEMENT);
        epicsThreadSleep(.5);		/* wait for it to happen */
      } else {
        PVPUT(vBusy, MOTOR_BUSY);	/* tell the world we are busy */
      }
      if (vOrient == ORIENT_TOP_BOTTOM) { 
        pos_ag = t_set;  pos_bg = b_set;
      } else { 
        pos_ag = b_set;  pos_bg = t_set;
      }
      while (!s_sevr) {		/* read until no more input data */
        READ_HSC();		/* process generic serial port */
        /* discard possibly outdated messages involving vID */
        id[0] = 0;
        sscanf(s_ainp, "%%%s", id);
        if (!strcmp(id, vID)) {
          DEBUG_PRINT2(2,"discarding vID message '%s' id='%s'\n", s_tinp, id);
        } else {
          INPUT_TO_FIFO();
        }
      }
      SEND_MOVE(v, vID, vOrigin, b, t, v0, height);
    } state idle

    /*
     * an axis that was not read is, before its position: a read may wait, so
     * not beside a move
     */
    when ((locate || h_early || v_early) && !hBusy && !vBusy
    &&    (RETRY_DUE(h) || RETRY_DUE(v))) {
    } state init_limits
    when ((h_early || v_early) && !hBusy && !vBusy && delay(LATE_ANSWER)) {
    } state init_limits

    /*
     * user can request device to resend coordinates
     */
    when (locate) { 	/* poll the generic serial port for input */
      /*
       * users have requested some mention of the associated serial port name
       * reset here in case some curious user changed it
       */
      strcpy (port, macValueGet("S"));
      pvPut(port);
      PVPUT(locate, 0);
      WRITE_HSC (TMOD_WRITE, "ALL", HSC1_POSITION_INQUIRY);
      epicsThreadSleep(.1);
      ++h_silent;
      ++v_silent;
      while (!s_sevr) {		/* read until no more input data */
        DEBUG_PRINT(10,"locate: calling READ_HSC");
        READ_HSC();		/* process generic serial port */
        if (!s_sevr) INPUT_TO_FIFO();	/* put input string into FIFO */
      }
      DEBUG_PRINT(10,"locate: s_sevr = TRUE");
    } state idle

    /*
     * an axis gave no position in the last locates
     * One can be a read loop skipped on a stale SEVR.
     */
    when (h_silent >= COMM_ERROR_LOCATES || v_silent >= COMM_ERROR_LOCATES) {
      if (h_silent >= COMM_ERROR_LOCATES) LOSE(h, hBusy, l, r, h0, width);
      if (v_silent >= COMM_ERROR_LOCATES) LOSE(v, vBusy, b, t, v0, height);
    } state idle

    /*
     * things to do in the background ...
     */
    when ((hBusy || vBusy || ANSWER_DUE(h) || ANSWER_DUE(v)
           || (ALL_DUE && !BOTH_LOST))
    &&    delay (MOVING_POLL_INTERVAL)) { 
      PVPUT(locate, 1);		/* signal for a position update */
    } state idle
    when (KILL_OPEN && delay (KILL_POLL_INTERVAL)) {
      PVPUT(locate, 1);
    } state idle
    when (delay (IDLE_POLL_INTERVAL)) { 
      PVPUT(locate, 1);		/* signal for a position update */
      DEBUG_PRINT(2, "IDLE POLL");
    } state idle
  }

 /* 
 */
  state premove { 
    when () { 
      refused = NO_ERROR;
      if (ASKED(h, l, r, h0, width) && !PUTS_WAIT(h))
        TAKE_ORDER(h, l, r, h0, width, "H");
      if (ASKED(v, b, t, v0, height) && !PUTS_WAIT(v))
        TAKE_ORDER(v, b, t, v0, height, "V");
    } state idle
  }

 /* 
 */
  state process_response {
    entry {
      DEBUG_PRINT1(5, "process_response:entry numWords=%d", numWords);
    }
    /*
     * various error messages
     */
    when (numWords == -1) {
      /*
       * The last read of a series times out and returns nothing.
       * That's how we know we got everything there was to get.
       */
    } state idle
    when ( (numWords == 2) && (!strcmp(word2, "OK;")) ) { 
      /* Ignore command acknowledge from controller. */
    } state idle
    when ( (numWords >= 2) && (!strcmp(word2, "ERROR;")) ) {
      if (numWords == 2) {
        PVPUT(error, ERROR_UNKNOWN);
        /* C defect fixed: "%s" ran this message past the 40-byte errMsg
        ** for a reply id of 25 characters or more. */
        sprintf (errMsg, "%.24s: unknown error", id);
        pvPut(errMsg);
      } else {
        sscanf (word3, "%d", &error);
        pvPut(error);
        /* C defect fixed: C indexed the 14 hscErrors with any code, the
        ** reply's or, when it did not scan, a stale one such as 15-17. */
        if (error >= 0 && error < 14) {
          PVPUTSTR(errMsg, hscErrors[error]);
        } else {
          sprintf (errMsg, "%.24s: unknown error", id);
          pvPut(errMsg);
        }
      }
      /* the next position says where a refused move left the blades */
      if (!strcmp(id, hID) && h_state >= TARGET_SENT)
        ENTER(h, TARGET_STALE, l, r, h0, width);
      if (!strcmp(id, vID) && v_state >= TARGET_SENT)
        ENTER(v, TARGET_STALE, b, t, v0, height);
    } state idle
    /*
     * controller is busy
     */
    when ( (numWords == 2) && (!strcmp(word2, "BUSY;")) ) { 
      /* axes are moving */
      if (!strcmp(id, hID)) { 
        h_silent = 0;
        PVPUT(hBusy,   MOTOR_BUSY);
        if (h_state == TARGET_BESIDE)
          ENTER(h, TARGET_SENT, l, r, h0, width);
        STILL_MOVES(h, hID);
      } else if (!strcmp(id, vID)) {
        v_silent = 0;
        PVPUT(vBusy,   MOTOR_BUSY);
        if (v_state == TARGET_BESIDE)
          ENTER(v, TARGET_SENT, b, t, v0, height);
        STILL_MOVES(v, vID);
      }
      REST_ERROR();
    } state idle

    /*
     * position update
     */
    when ( (numWords == 4) && (!strcmp(word4, "DONE;")) ) { 
      /* position info received */
      sscanf (word2, "%d", &pos_a);
      sscanf (word3, "%d", &pos_b);
      REST_ERROR();
    } state update_positions

    when ( (numWords == 5) && (!strcmp(word2, "OK")) ) { 
      /* position info received */
      sscanf (word3, "%d", &pos_a);
      sscanf (word4, "%d", &pos_b);
      REST_ERROR();
    } state update_positions

    when () {
      /* keep us from getting stuck here */
      printf("xia_slit: did not understand reply: '%s' '%s' '%s' '%s' '%s' '%s'\n",
          word1, word2, word3, word4, word5, word6);
      epicsThreadSleep(.1);
    } state idle
  }

 /* 
 */
  state update_positions {
    when () {
      /* did we get where we want to go? */
      /* horizontal */
      if (!strcmp(id, hID)) { 
        h_silent = 0;
        h_killed = 0;
        if (h_state != TARGET_LOST) {
          if (ANSWER_DUE(h)) TAKE_ALL(h, l, r, h0, width);
          pos_ag = RAW_TO_DIAL(pos_a, hOrigin);
          pos_bg = RAW_TO_DIAL(pos_b, hOrigin);
          if (hOrient == ORIENT_LEFT_RIGHT) { 
            l_old = pos_ag;	r_old = pos_bg;
            raw_a = DIAL_TO_RAW(l_set, hOrigin);
            raw_b = DIAL_TO_RAW(r_set, hOrigin);
          } else { 
            r_old = pos_ag;	l_old = pos_bg;
            raw_a = DIAL_TO_RAW(r_set, hOrigin);
            raw_b = DIAL_TO_RAW(l_set, hOrigin);
          }
          h0_old = (r_old-l_old)/2;	width_old = l_old+r_old;
          arrived = (pos_a == raw_a) && (pos_b == raw_b);
          DEBUG_PRINT3(5,"hDONE: pos_a = %d, pos_b = %d, arrived = %d", pos_a, pos_b, arrived);
          PVPUT(l_RB, l_old);
          PVPUT(r_RB, r_old);
          PVPUT(width_RB, width_old);
          PVPUT(h0_RB, h0_old);
        }
        TARGETS_READ(h, hBusy, l, r, h0, width);
      }
      /* vertical */
      if (!strcmp(id, vID)) { 
        v_silent = 0;
        v_killed = 0;
        if (v_state != TARGET_LOST) {
          if (ANSWER_DUE(v)) TAKE_ALL(v, b, t, v0, height);
          pos_ag = RAW_TO_DIAL(pos_a, vOrigin);
          pos_bg = RAW_TO_DIAL(pos_b, vOrigin);
          if (vOrient == ORIENT_TOP_BOTTOM) { 
            t_old = pos_ag;	b_old = pos_bg;
            raw_a = DIAL_TO_RAW(t_set, vOrigin);
            raw_b = DIAL_TO_RAW(b_set, vOrigin);
          } else { 
            b_old = pos_ag;	t_old = pos_bg;
            raw_a = DIAL_TO_RAW(b_set, vOrigin);
            raw_b = DIAL_TO_RAW(t_set, vOrigin);
          }
          v0_old = (t_old-b_old)/2;	height_old = t_old+b_old;
          arrived = (pos_a == raw_a) && (pos_b == raw_b);
          DEBUG_PRINT3(5,"vDONE: pos_a = %d, pos_b = %d, arrived = %d", pos_a, pos_b, arrived);
          PVPUT(t_RB, t_old);
          PVPUT(b_RB, b_old);
          PVPUT(height_RB, height_old);
          PVPUT(v0_RB, v0_old);
        }
        TARGETS_READ(v, vBusy, b, t, v0, height);
      }
    } state idle
  }

}

/*
#############################################################################
#  Illinois Open Source License
#  University of Illinois
#  Open Source License
#
#
#  Copyright (c) 2004,  UNICAT.  All rights reserved.
#
#
#  Developed by:
#
#  UNICAT, Advanced Photon Source, Argonne National Laboratory
#
#  Frederick Seitz Materials Research Laboratory,
#  University of Illinois at Urbana-Champaign
#
#  http://www.uni.aps.anl.gov
#
#  Permission is hereby granted, free of charge, to any person obtaining a
#  copy of this software and associated documentation files (the
#  "Software"), to deal with the Software without restriction, including
#  without limitation the rights to use, copy, modify, merge, publish,
#  distribute, sublicense, and/or sell copies of the Software, and to
#  permit persons to whom the Software is furnished to do so, subject to
#  the following conditions:
#
#
#  Redistributions of source code must retain the above copyright notice,
#  this list of conditions and the following disclaimers.
#
#
#  Redistributions in binary form must reproduce the above copyright
#  notice, this list of conditions and the following disclaimers in the
#  documentation and/or other materials provided with the distribution.
#
#
#  Neither the names of UNICAT, Frederick Seitz Materials Research
#  Laboratory, University of Illinois at Urbana-Champaign,
#  nor the names of its contributors may be used to endorse or promote
#  products derived from this Software without specific prior written
#  permission.
#
#
#  THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS
#  OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF
#  MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT.
#  IN NO EVENT SHALL THE CONTRIBUTORS OR COPYRIGHT HOLDERS BE LIABLE FOR
#  ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT,
#  TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE
#  SOFTWARE OR THE USE OR OTHER DEALINGS WITH THE SOFTWARE.
#############################################################################
 */
