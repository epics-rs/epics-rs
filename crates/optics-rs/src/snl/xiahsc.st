program xiahsc ("name=hsc1, S=ito:serial:b0, P=ito:, HSC=hsc1:")

option +r;  /* re-usable code, can load more than once */
option +d;  /* turn ON run-time debugging messages */

/*
 * usage:
 ld < /home/disk2/ioc/share/synApps/R4_0/uniApp/src/O.ppc604/xiahsc.o
 seq &xiahsc, "name=hsc4, P=jfk:, HSC=hsc4:, S=jfk:serialOI:b3"
 seq &xiahsc, "name=hsc1, P=sfo:, HSC=hsc1:, S=sfo:serialOI:b0"
 
 * to kill the running sequence program:
 td "hsc4"

       WISH LIST for XIAHSC
       ====================
   * support device aliases
   * motor velocity control
   * gear backlash setting
   * status bits
   * progress indication (not provided on device)
   * support for INQUIRY command
   * user coordinates
   * user can change the serial port to be used

 */

/*------------------------------------------------ 
  ------------------------------------------------   general purpose
  ------------------------------------------------ */

#define ASSIGN(SIZE, LOCAL_VAR, PV) \
        SIZE LOCAL_VAR;             \
        assign LOCAL_VAR to PV;

#define ASSIGN_MONITOR(SIZE, LOCAL_VAR, PV) \
        ASSIGN(SIZE, LOCAL_VAR, PV)         \
        monitor LOCAL_VAR;

#define ASSIGN_MON_FLAG(SIZE, LOCAL_VAR, PV, LOCAL_FLAG) \
        ASSIGN_MONITOR(SIZE, LOCAL_VAR, PV)              \
        evflag LOCAL_FLAG;                               \
        sync   LOCAL_VAR LOCAL_FLAG;

/* each monitor waits in a queue: LOCAL_VAR changes at pvGetQ only */
#define ASSIGN_MON_QUEUE(SIZE, LOCAL_VAR, PV, LOCAL_FLAG) \
        ASSIGN_MONITOR(SIZE, LOCAL_VAR, PV)               \
        evflag LOCAL_FLAG;                                \
        syncQ  LOCAL_VAR to LOCAL_FLAG 100;

#define PVPUT(PV,VAL)  {PV = (VAL);  pvPut(PV);}
#define PVPUTSTR(MSG,TEXT)  {strcpy(MSG, TEXT); pvPut(MSG);}
#define MIN(A,B,C) {if ((A)<(B)) {C=(A);} else {C=(B);}}
#define MAX(A,B,C) {if ((A)>(B)) {C=(A);} else {C=(B);}}

#define DEBUG_PRINT(DEBUG_LEVEL,FMT)		\
  if (xiahscDebug >= DEBUG_LEVEL) {		\
    printf("(%s,%d): ", __FILE__, __LINE__);	\
    printf(FMT);				\
    printf("\n");				\
  }

#define DEBUG_PRINT1(DEBUG_LEVEL,FMT,V)	\
  if (xiahscDebug >= DEBUG_LEVEL) {		\
    printf("(%s,%d): ", __FILE__, __LINE__);	\
    printf(FMT,V);				\
    printf("\n");				\
  }

#define DEBUG_PRINT2(DEBUG_LEVEL,FMT,V1,V2)	\
  if (xiahscDebug >= DEBUG_LEVEL) {		\
    printf("(%s,%d): ", __FILE__, __LINE__);	\
    printf(FMT,V1,V2);				\
    printf("\n");				\
  }

#define DEBUG_PRINT3(DEBUG_LEVEL,FMT,V1,V2,V3)	\
  if (xiahscDebug >= DEBUG_LEVEL) {		\
    printf("(%s,%d): ", __FILE__, __LINE__);	\
    printf(FMT,V1,V2,V3);				\
    printf("\n");				\
  }

/*------------------------------------------------ 
  ------------------------------------------------   assignments
  ------------------------------------------------ */


    /**** 
     **** asyn record (was generic serial record)
     ****/
ASSIGN        (string, s_ainp,  "{S}.AINP")
ASSIGN        (string, s_aout,  "{S}.AOUT")
ASSIGN        (short,  s_baud,  "{S}.BAUD")
ASSIGN        (short,  s_dbit,  "{S}.DBIT")
ASSIGN        (short,  s_fctl,  "{S}.FCTL")
/* ASSIGN        (short,  s_idel,  "{S}.IDEL") */
ASSIGN        (string,  s_ieos,  "{S}.IEOS") /* replaces idel */
ASSIGN        (short,  s_ifmt,  "{S}.IFMT")
ASSIGN_MONITOR(short,  s_nord,  "{S}.NORD")
ASSIGN        (short,  s_nrrd,  "{S}.NRRD")
/* ASSIGN        (short,  s_odel,  "{S}.ODEL") */
ASSIGN        (string,  s_oeos,  "{S}.OEOS") /* replaces odel */
ASSIGN        (short,  s_ofmt,  "{S}.OFMT")
ASSIGN_MONITOR(short,  s_proc,  "{S}.PROC")
ASSIGN        (short,  s_prty,  "{S}.PRTY")
ASSIGN        (short,  s_sbit,  "{S}.SBIT")
ASSIGN        (short,  s_scan,  "{S}.SCAN")
ASSIGN        (int,    s_nawt,  "{S}.NAWT")
ASSIGN        (short,  s_tmod,  "{S}.TMOD")
/* ASSIGN_MONITOR(long,   s_tmot,  "{S}.TMOT") */
ASSIGN_MONITOR(double,   s_tmot,  "{S}.TMOT") /* was long milliseconds */


    /**** 
     **** XIAHSC database 
     ****/
ASSIGN         (string, port,      "{P}{HSC}port")
ASSIGN_MON_FLAG(string, hID,       "{P}{HSC}hID",     hID_mon)
ASSIGN_MON_FLAG(string, vID,       "{P}{HSC}vID",     vID_mon)
ASSIGN_MON_FLAG(short,  hOrient,   "{P}{HSC}hOrient", hOrient_mon)
ASSIGN_MON_FLAG(short,  vOrient,   "{P}{HSC}vOrient", vOrient_mon)
ASSIGN         (short,  hBusy,     "{P}{HSC}hBusy")
ASSIGN         (short,  vBusy,     "{P}{HSC}vBusy")
ASSIGN_MON_QUEUE(short, stop,      "{P}{HSC}stop",    stop_mon)	/* also one released at once */
ASSIGN_MONITOR (short,  locate,    "{P}{HSC}locate")
ASSIGN_MONITOR (short,  init,      "{P}{HSC}init")
ASSIGN_MONITOR (short,  enable,    "{P}{HSC}enable")
ASSIGN_MONITOR (short,  calibrate, "{P}{HSC}calib")
ASSIGN_MON_QUEUE(double, t,         "{P}{HSC}t",       t_mon)
ASSIGN_MONITOR (double, t_hi,      "{P}{HSC}t.HOPR")
ASSIGN_MONITOR (double, t_lo,      "{P}{HSC}t.LOPR")
ASSIGN         (double, t_drvh,    "{P}{HSC}t.DRVH")
ASSIGN         (double, t_drvl,    "{P}{HSC}t.DRVL")
ASSIGN_MONITOR (double, t_RB,      "{P}{HSC}tRB")
ASSIGN_MON_QUEUE(double, l,         "{P}{HSC}l",       l_mon)
ASSIGN_MONITOR (double, l_hi,      "{P}{HSC}l.HOPR")
ASSIGN_MONITOR (double, l_lo,      "{P}{HSC}l.LOPR")
ASSIGN         (double, l_drvh,    "{P}{HSC}l.DRVH")
ASSIGN         (double, l_drvl,    "{P}{HSC}l.DRVL")
ASSIGN_MONITOR (double, l_RB,      "{P}{HSC}lRB")
ASSIGN_MON_QUEUE(double, b,         "{P}{HSC}b",       b_mon)
ASSIGN_MONITOR (double, b_hi,      "{P}{HSC}b.HOPR")
ASSIGN_MONITOR (double, b_lo,      "{P}{HSC}b.LOPR")
ASSIGN         (double, b_drvh,    "{P}{HSC}b.DRVH")
ASSIGN         (double, b_drvl,    "{P}{HSC}b.DRVL")
ASSIGN_MONITOR (double, b_RB,      "{P}{HSC}bRB")
ASSIGN_MON_QUEUE(double, r,         "{P}{HSC}r",       r_mon)
ASSIGN_MONITOR (double, r_hi,      "{P}{HSC}r.HOPR")
ASSIGN_MONITOR (double, r_lo,      "{P}{HSC}r.LOPR")
ASSIGN         (double, r_drvh,    "{P}{HSC}r.DRVH")
ASSIGN         (double, r_drvl,    "{P}{HSC}r.DRVL")
ASSIGN_MONITOR (double, r_RB,      "{P}{HSC}rRB")
ASSIGN_MON_QUEUE(double, h0,        "{P}{HSC}h0",      h0_mon)
ASSIGN_MONITOR (double, h0_hi,     "{P}{HSC}h0.HOPR")
ASSIGN_MONITOR (double, h0_lo,     "{P}{HSC}h0.LOPR")
ASSIGN         (double, h0_drvh,   "{P}{HSC}h0.DRVH")
ASSIGN         (double, h0_drvl,   "{P}{HSC}h0.DRVL")
ASSIGN_MONITOR (double, h0_RB,     "{P}{HSC}h0RB")
ASSIGN_MON_QUEUE(double, v0,        "{P}{HSC}v0",      v0_mon)
ASSIGN_MONITOR (double, v0_hi,     "{P}{HSC}v0.HOPR")
ASSIGN_MONITOR (double, v0_lo,     "{P}{HSC}v0.LOPR")
ASSIGN         (double, v0_drvh,   "{P}{HSC}v0.DRVH")
ASSIGN         (double, v0_drvl,   "{P}{HSC}v0.DRVL")
ASSIGN_MONITOR (double, v0_RB,     "{P}{HSC}v0RB")
ASSIGN_MON_QUEUE(double, width,     "{P}{HSC}width",   width_mon)
ASSIGN_MONITOR (double, width_hi,  "{P}{HSC}width.HOPR")
ASSIGN_MONITOR (double, width_lo,  "{P}{HSC}width.LOPR")
ASSIGN         (double, width_drvh, "{P}{HSC}width.DRVH")
ASSIGN         (double, width_drvl, "{P}{HSC}width.DRVL")
ASSIGN_MONITOR (double, width_RB,  "{P}{HSC}widthRB")
ASSIGN_MON_QUEUE(double, height,    "{P}{HSC}height",  height_mon)
ASSIGN_MONITOR (double, height_hi, "{P}{HSC}height.HOPR")
ASSIGN_MONITOR (double, height_lo, "{P}{HSC}height.LOPR")
ASSIGN         (double, height_drvh, "{P}{HSC}height.DRVH")
ASSIGN         (double, height_drvl, "{P}{HSC}height.DRVL")
ASSIGN_MONITOR (double, height_RB, "{P}{HSC}heightRB")
ASSIGN         (int,    error,     "{P}{HSC}error")
ASSIGN         (string, errMsg,    "{P}{HSC}errMsg")

ASSIGN_MONITOR (int,  xiahscDebug, "{P}{HSC}debug")

    /****  
     **** local variables 
     ****/
char   scratch[256];
char   myChar;
double dScratch;
/*long   numWords; tmm changed to int for 64-bit linux */
int   numWords;
string word1;         string word2; string word3; 
string word4;         string word5; string word6;
/*long   pos_a;         long   pos_b; tmm changed to int for 64-bit linux */
int   pos_a;         int   pos_b;
double pos_ag;        double pos_bg;
string id;            short  hasID;
string hscErrors[14];
double t_old;         double l_old;	/* as read back */
double b_old;         double r_old;
double width_old;     double height_old;
double h0_old;        double v0_old;
int    h_state;       int    v_state;	/* TARGET_... */
int    h_silent;      int    v_silent;	/* locates in a row without a position or BUSY */
double t_set;         double l_set;	/* the target in force */
double b_set;         double r_set;
double width_set;     double height_set;
double h0_set;        double v0_set;
double t_ask;         double l_ask;	/* a put not in the target yet */
double b_ask;         double r_ask;
double width_ask;     double height_ask;
double h0_ask;        double v0_ask;
double t_at;          double l_at;	/* when it was made, 0 = there is none */
double b_at;          double r_at;
double width_at;      double height_at;
double h0_at;         double v0_at;
double t_own_at;      double l_own_at;	/* the time of the record behind our last write */
double b_own_at;      double r_own_at;
double width_own_at;  double height_own_at;
double h0_own_at;     double v0_own_at;
double t_void;        double l_void;	/* what we wrote at the last stop */
double b_void;        double r_void;
double width_void;    double height_void;
double h0_void;       double v0_void;
double first;
double shown;
double cut;
double wrote;         double made;	/* the times of our own write and of a monitor */
double ours;
double voided;
double zero_at;
double center;        double gap;
int    refused;       int    seen;
int    init_delay;
int    i;
int    count;
int    hOrigin;      int    vOrigin;
int    hOuterLimit;  int    vOuterLimit;
string hsc_command;
string hsc_response;
int    failed;		/* severity of our last command: 0 if it was written */
int    got;		/* its last processing gave a text */
int    texts;
int    h_missed;	/* an answer to READ_LIMITS did not come, and still may */
int    v_missed;
int    h_crossed;	/* the origin just read was not below the outer limit */
int    v_crossed;
int    crossed;
double h_killed;	/* when h was stopped last, or 0 when it stood or */
double v_killed;	/* was sent a move since */
double lost_at;		/* when comm_error was entered */
int    kill_due;	/* init has to stop the motors, of all slits on the line */
double kill_at;		/* upTime when that was asked last */
double before;
int    h_valid;
int    v_valid;


%% #include <math.h>
%% #include <string.h>
%% #include <epicsThread.h>
%% #include <epicsTime.h>
/*
%% static int i;
*/

%% static double putTime(epicsTimeStamp at) { return at.secPastEpoch + at.nsec / 1e9; }
%% static double timeNow(void) { epicsTimeStamp now; epicsTimeGetCurrent(&now); return putTime(now); }
%% static double upTime(void) { return epicsMonotonicGet() / 1e9; }
#include "hsc1Answer.h"

/*------------------------------------------------ 
  ------------------------------------------------   macros
  ------------------------------------------------ */

#define SCAN_PASSIVE    0
#define SCAN_RAPID      7
#define TMOD_WRITE_READ 0
#define TMOD_WRITE      1
#define TMOD_READ       2
#define LINE_FEED       "\n"	/* was 10 for generic serial record */
#define CARRIAGE_RETURN "\r"	/* was 13 for generic serial record */
#define ORIENT_LEFT_RIGHT      0
#define ORIENT_RIGHT_LEFT      1
#define ORIENT_TOP_BOTTOM      0
#define ORIENT_BOTTOM_TOP      1
#define MOTOR_IDLE             0
#define MOTOR_BUSY             1
#define STOP_IDLE              0
#define STOP_STOP              1
#define CALIBRATE_DONE         0
#define CALIBRATE_START        1

#define BAUD_9600	6 /* was 5 for serial record */
#define DBIT_8		4 /* was 3 for serial record */
#define SBIT_1		1 /* was 0 for serial record */
#define PRTY_NONE	1 /* was 0 for generic serial */
#define FCTL_NONE	1 /* was 0 for serial record */

#define MOVING_POLL_INTERVAL         0.25
#define IDLE_POLL_INTERVAL           5.0
#define SILENT_LOCATES               3	/* in a row, then the axis is lost */
#define MOVE_TIMEOUT               (5 * 60.0)
#define MOVE_HESITATION              0.1
#define ERROR_RECONNECT_INTERVAL   30.0
/* the look after a stop re-enters comm_error, and that starts its delay anew */
#define RECONNECT_DUE  (delay (ERROR_RECONNECT_INTERVAL)			\
                        || lost_at + ERROR_RECONNECT_INTERVAL < timeNow ()	\
                        || lost_at > timeNow ())
#define KILL_TIME                  0.5	/* until a stopped axis stands */
#define KILL_POLL_INTERVAL         1.0	/* for an axis that has not answered since */
/* a move asked before the last stop can still run */
#define KILL_OPEN  (kill_at + MOVE_TIMEOUT > upTime ())
#define KILL_DUE   (kill_due && KILL_OPEN)
#define KILL_LOOK  ((h_killed || v_killed) && KILL_OPEN)

#define STEPS_PER_mm    400

/*
 * there are 14 error messages from the HSC
 * (numbered in HSC from 0-13, I move them to 1-14)
 * error 0 means no error
 */
#define NO_ERROR                 0
#define ERROR_SOFT_LIMITS       15
#define ERROR_UNKNOWN		16
#define ERROR_BAD_ID		17
#define ERROR_COMM_ERROR	18



#define MAJOR_ALARM       2
#define BUSY_TICKS    1000	/* 2 seconds */
#define STRANGE_TEXTS   10	/* in a row, then there is no answer */

/*
 * Only this has the asyn record process, and it returns when the record is
 * done, however late that is: AOUT, TMOD, SEVR and AINP belong to one
 * processing at a time. No command is overwritten or repeated by the next one,
 * and none has a text of before for its reply. (C gave the record .3 seconds.)
 */
#define PROCESS(VAR, MODE)  {						\
  pvGet (s_ainp);							\
  before = putTime (pvTimeStamp (s_ainp));				\
  PVPUT (s_tmod, MODE);							\
  pvPut (VAR, ASYNC);							\
  for (i = 0; !pvPutComplete (VAR); i++) {				\
    if (i == BUSY_TICKS) REPORT_COMM_ERROR ("asyn record busy");	\
    epicsThreadSleep(.002);						\
  }									\
  pvGet (s_ainp);							\
  /* a disabled record keeps its time, and its old text */		\
  got = !pvSeverity (s_ainp)						\
        && putTime (pvTimeStamp (s_ainp)) != before;			\
}

/*
 * A command that the port could not write is no alarm of the asyn record. Nor
 * is one that the record did not take: it is disabled, or its IOC is away.
 */
#define WRITE_HSC(MODE, HSC_ID, HSC_COMMAND)  {				\
  if (!failed) {							\
   sprintf (hsc_command, "!%s %s", HSC_ID, HSC_COMMAND);		\
   DEBUG_PRINT1(10,"WRITE_HSC: <%s>", hsc_command);			\
   PVPUT(s_scan,  SCAN_PASSIVE);					\
   PVPUTSTR(s_ieos,  LINE_FEED);					\
   PVPUTSTR(s_oeos,  CARRIAGE_RETURN);					\
   strcpy (s_aout, hsc_command);					\
   PROCESS (s_aout, MODE);						\
   pvGet (s_nawt);							\
   if (pvSeverity (s_ainp) > 0) failed = pvSeverity (s_ainp);		\
   else if (!got || pvSeverity (s_nawt)					\
            || s_nawt < strlen (hsc_command)) failed = MAJOR_ALARM;	\
  }									\
}

/*
 * A text that does not answer the command is a late one: it is dropped, and
 * the next is read. If none comes the controller is not silent, and this is no
 * communications error.
 */
#define WRITE_READ_HSC(HSC_ID, HSC_COMMAND)  {				\
  got = 0;								\
  WRITE_HSC(TMOD_WRITE_READ, HSC_ID, HSC_COMMAND);			\
  for (texts = 1; got && !isAnswer (hsc_command, s_ainp); texts++) {	\
    DEBUG_PRINT2(10,"WRITE_READ_HSC: <%s> dropped %s", hsc_command, s_ainp); \
    got = 0;								\
    if (texts < STRANGE_TEXTS) { s_proc = 1;  PROCESS (s_proc, TMOD_READ); } \
  }									\
  if (got) strcpy (hsc_response, s_ainp);				\
  else strcpy (hsc_response, "");					\
  DEBUG_PRINT2(10,"WRITE_READ_HSC: <%s> -> %s", hsc_command, hsc_response); \
}

/* Every stop of all is asked here, and due until it is written once. */
#define OWE_KILL()  { kill_due = 1;  kill_at = upTime (); }
#define KILL_ALL()  { OWE_KILL ();  KILL_AGAIN (); }
#define SEND_KILL()  {							\
  WRITE_HSC (TMOD_WRITE, "ALL", HSC1_KILL_MOVEMENT);			\
  kill_due = failed;							\
  if (!failed) h_killed = v_killed = timeNow ();			\
}
#define KILL_AGAIN()  {							\
  SEND_KILL ();								\
  epicsThreadSleep(.1); /* wait for it to happen */			\
}

/*
 * The axis still moves. A stop that went into a connection that had just died
 * counts as written and is lost: then this axis alone is stopped again.
 */
#define STILL_MOVES(AXIS, ID)  {					\
  if (AXIS##_killed && KILL_OPEN					\
      && (AXIS##_killed + KILL_TIME < timeNow ()			\
          || AXIS##_killed > timeNow ())) {				\
    WRITE_HSC (TMOD_WRITE, ID, HSC1_KILL_MOVEMENT);			\
    if (!failed) AXIS##_killed = timeNow ();				\
  }									\
}

/* The same for an axis whose position is not asked for. */
#define LOOK_AFTER_KILL(AXIS, ID)  {					\
  if (AXIS##_killed) {							\
    WRITE_READ_HSC (ID, HSC1_POSITION_INQUIRY);				\
    if (strstr (hsc_response, "BUSY;")) {				\
      STILL_MOVES (AXIS, ID);						\
    } else if (got) AXIS##_killed = 0;					\
  }									\
}

#define S_PORT_CONFIG(BAUD, DBIT, SBIT, PRTY, FCTL)   { \
      PVPUT (s_baud,  BAUD);				\
      PVPUT (s_dbit,  DBIT);				\
      PVPUT (s_sbit,  SBIT);				\
      PVPUT (s_prty,  PRTY);				\
      PVPUT (s_fctl,  FCTL); }

#define RAW_TO_DIAL(A, ORIGIN) ( 1.0*(A-ORIGIN)/STEPS_PER_mm )
#define DIAL_TO_RAW(A, ORIGIN) ( (A) * STEPS_PER_mm + 0.5 + ORIGIN )

#define LIMIT_TEST(LO,VAL,HI)	( (LO <= VAL) && (VAL <= HI) )

/*
 * The targets of an axis: LOW and HIGH are its blades (l and r, b and t),
 * CENTER and GAP the same two said otherwise (h0 and width, v0 and height).
 *   x       what the record holds: the last put seen, or our own
 *   x_set   the target in force; h_state or v_state says what it is.
 *           Only this is ever sent.
 *   x_ask   a client's put that is not in the target yet, made at the time
 *           x_at; there is none while x_at is 0
 *   x_own_at  the time of the record behind our last write: SHOW knows its
 *           puts until then
 *   x_void  what VOID wrote into it at a stop, until another value follows
 */
#define TARGET_LOST	0	/* origin or outer limit not read: no moves */
#define TARGET_STALE	1	/* killed or calibrated and not read since: puts wait */
#define TARGET_READ	2	/* as read back */
#define TARGET_ASKED	3	/* taken from a client, not sent */
#define TARGET_SENT	4	/* sent, the end of the move not seen */

#define PUT_SEEN(LOW, HIGH, CENTER, GAP)				\
  (efTest (LOW##_mon) || efTest (HIGH##_mon)				\
   || efTest (CENTER##_mon) || efTest (GAP##_mon))
#define ASKED(LOW, HIGH, CENTER, GAP)					\
  (PUT_SEEN (LOW, HIGH, CENTER, GAP)					\
   || LOW##_at || HIGH##_at || CENTER##_at || GAP##_at)

/* also set by a release and by our own putting back: idle looks */
#define STOP_SEEN	efTest (stop_mon)

#define FIRST(VAR) {							\
  pvGet (VAR);								\
  VAR##_set = VAR;							\
  VAR##_void = NO_VOID;							\
}

#define KEEP(VAR) {							\
  VAR##_ask = VAR;							\
  VAR##_at = putTime (pvTimeStamp (VAR));				\
}

/*
 * A monitor is a put if its value is another than the one before: a change of
 * alarm alone, as at the first processing of a record, posts too. Our own
 * writes are taken out of the queue in SHOW, and that of a stop is known by its
 * value.
 */
#define NEWS(VAR) {							\
  if (VAR != shown && VAR != VAR##_void) KEEP (VAR);			\
  NOW_SHOWS (VAR, VAR);							\
}
/* what VOID wrote is a value like any other once it is replaced */
#define NO_VOID 1e300
#define NOW_SHOWS(VAR, PLACE) {						\
  if (shown == VAR##_void && shown != PLACE) VAR##_void = NO_VOID;	\
  shown = PLACE;							\
}
#define PUTS(VAR) {							\
  shown = VAR;								\
  while (pvGetQ (VAR)) NEWS (VAR);					\
}

/*
 * The last put wins. A put of the value that the record held already is no
 * news: when one waits, the record's time says if it is one that SHOW knows,
 * or one more. Another value in the record comes as a monitor yet, and counts
 * then. Once a stop is seen the time says nothing: a mere processing after it
 * would bring back what it ends. The pvGet sets x_mon, and the pvGetQ that
 * finds no more clears it.
 */
#define TAKE(VAR) {							\
  if (efTestAndClear (VAR##_mon)) PUTS (VAR);				\
  if (VAR##_at) {							\
    shown = VAR;							\
    pvGet (VAR);							\
    if (VAR == shown && VAR != VAR##_void && !STOP_SEEN			\
        && putTime (pvTimeStamp (VAR)) != VAR##_own_at) KEEP (VAR);	\
    VAR = shown;							\
    PUTS (VAR);		/* a put since then is still in the queue */	\
  }									\
}
/*
 * A put that an earlier TAKE did not see is taken before a later one of
 * another target. One round is always made: a put may wait without an event.
 */
#define TAKE_ALL(LOW, HIGH, CENTER, GAP) {				\
  for (i = 1; (i || PUT_SEEN (LOW, HIGH, CENTER, GAP)) && !STOP_SEEN;	\
       i = 0) {								\
    TAKE (LOW); TAKE (HIGH); TAKE (CENTER); TAKE (GAP);			\
  }									\
}

#define DROP(VAR) {							\
  efClear (VAR##_mon);							\
  shown = VAR;								\
  while (pvGetQ (VAR)) NOW_SHOWS (VAR, VAR);				\
  VAR##_at = 0;								\
}
#define DROP_ALL(LOW, HIGH, CENTER, GAP) {				\
  DROP (LOW); DROP (HIGH); DROP (CENTER); DROP (GAP);			\
}

/*
 * What the record makes of a value: it limits it to DRVL..DRVH, if there are
 * such limits.
 */
#define CUT(VAR, PLACE) {						\
  pvGet (VAR##_drvh);							\
  pvGet (VAR##_drvl);							\
  cut = PLACE;								\
  if (VAR##_drvh > VAR##_drvl) {					\
    MIN (cut, VAR##_drvh, cut);						\
    MAX (cut, VAR##_drvl, cut);						\
  }									\
}
#define SHOW_TICKS 100
/*
 * Put the target in force into its record, unless a client's put is there. It
 * is written only if that changes what the record shows: then it comes back as
 * a monitor, and is waited for here. A client can put the same value just then:
 * ours is the last one of that value made before our pvPut returned. If the
 * last processing of the record left no monitor, it was of the value that the
 * record held: a client's put just before our write, and the monitor is that
 * put's, or just after it. A mere processing (SCAN, FLNK) looks the same, and
 * counts as one too, but not after a stop: then nothing but a put moves a blade.
 */
#define SHOW(AXIS, VAR) {						\
  if (!VAR##_at) PUTS (VAR);						\
  if (!VAR##_at && VAR != VAR##_set) {					\
    CUT (VAR, VAR##_set);						\
    if (VAR != cut) {							\
      shown = VAR;							\
      PVPUT (VAR, cut);							\
      wrote = timeNow ();						\
      pvGet (VAR);							\
      VAR##_own_at = putTime (pvTimeStamp (VAR));			\
      ours = 0;								\
      seen = 0;								\
      for (i = 0; !seen && i < SHOW_TICKS; i++) {			\
        while (pvGetQ (VAR)) {						\
          made = putTime (pvTimeStamp (VAR));				\
          if (VAR == cut && (!ours || made <= wrote)) {			\
            ours = made;  NOW_SHOWS (VAR, cut);				\
          } else NEWS (VAR);						\
          if (made >= VAR##_own_at) seen = 1;				\
        }								\
        if (!seen) epicsThreadSleep(.002);				\
      }									\
      if (seen) VAR##_void = NO_VOID;	/* it was written before */	\
      else if (!ours) NOW_SHOWS (VAR, cut);	/* MDEL held it back */	\
      VAR = shown;							\
      if (!seen && ours && VAR == cut && AXIS##_state != TARGET_STALE) {	\
        VAR##_ask = cut;						\
        VAR##_at = VAR##_own_at <= wrote ? ours : VAR##_own_at;		\
      }									\
    }									\
  }									\
}
#define SHOW_ALL(AXIS, LOW, HIGH, CENTER, GAP) {			\
  SHOW (AXIS, LOW); SHOW (AXIS, HIGH);					\
  SHOW (AXIS, CENTER); SHOW (AXIS, GAP);				\
}

/*
 * A move is sent to what the records take, but a blade that stands past its
 * limit stays.
 */
#define ORDER(VAR, PLACE) {						\
  if (VAR##_set != PLACE) { CUT (VAR, PLACE); VAR##_set = cut; }	\
}
/*
 * The one place that changes the state of an axis' targets. ASKED takes them
 * from pos_ag, pos_bg, center and gap.
 */
#define ENTER(AXIS, STATE, LOW, HIGH, CENTER, GAP) {			\
  AXIS##_state = STATE;							\
  if (AXIS##_state == TARGET_ASKED) {					\
    ORDER (LOW, pos_ag);          ORDER (HIGH, pos_bg);			\
    ORDER (CENTER, center);       ORDER (GAP, gap);			\
  }									\
}

/* a position was read: it is the target, unless one waits to be sent */
#define TARGETS_READ(AXIS, LOW, HIGH, CENTER, GAP) {			\
  if (AXIS##_state != TARGET_ASKED) {					\
    LOW##_set = LOW##_old;        HIGH##_set = HIGH##_old;		\
    CENTER##_set = CENTER##_old;  GAP##_set = GAP##_old;		\
    SHOW_ALL (AXIS, LOW, HIGH, CENTER, GAP);				\
    ENTER (AXIS, TARGET_READ, LOW, HIGH, CENTER, GAP);			\
  }									\
}

/*
 * Killed or calibrated at the time "voided": what was read or sent, and what
 * was asked until then, is void. A later put waits for the next position. One
 * that is dated in the future was made before the clock was set back.
 */
#define IS_VOID(AT) ((AT) <= voided || (AT) > timeNow ())
/*
 * The record still holds the target that is void now: a put of it would be no
 * news, and its time tells no put from a mere processing (SCAN, FLNK, PROC, a
 * new alarm limit). So it is written again at once, a hair off, as nobody types
 * it: from then on each put is news, and a processing is none. Only a put of the
 * void value that comes before our write is lost, as in C. Its monitor is not
 * waited for: that would hold up what follows a stop. There is no second one
 * while the first stands: only so its value tells which monitor is ours.
 */
#define HAIR 1e-9
#define VOID(VAR) {							\
  PUTS (VAR);								\
  if (IS_VOID (VAR##_at)) VAR##_at = 0;					\
  if (!VAR##_at && VAR##_void == NO_VOID) {				\
    CUT (VAR, VAR);							\
    VAR##_void = cut + HAIR <= VAR##_drvh ? cut + HAIR : cut - HAIR;	\
    VAR##_set = VAR##_void;						\
    shown = VAR;							\
    PVPUT (VAR, VAR##_void);						\
    VAR = shown;							\
  }									\
}
#define VOID_ORDERS(AXIS, LOW, HIGH, CENTER, GAP) {			\
  if (AXIS##_state != TARGET_LOST) {					\
    VOID (LOW); VOID (HIGH); VOID (CENTER); VOID (GAP);			\
    ENTER (AXIS, TARGET_STALE, LOW, HIGH, CENTER, GAP);			\
  }									\
}

/*
 * An axis that rests where its targets say has nothing to end at a stop, and
 * those that follow the targets are not to see one. Something else may have
 * moved it, though: its next move waits for the next position as well.
 */
#define STOP_ORDERS(AXIS, LOW, HIGH, CENTER, GAP) {			\
  if (AXIS##_state > TARGET_READ || AXIS##Busy				\
  ||  ASKED (LOW, HIGH, CENTER, GAP)) {					\
    VOID_ORDERS (AXIS, LOW, HIGH, CENTER, GAP);				\
  } else if (AXIS##_state != TARGET_LOST) {				\
    ENTER (AXIS, TARGET_STALE, LOW, HIGH, CENTER, GAP);			\
  }									\
}

#define EARLIER(A, B) (((A) > 0) && (((B) == 0) || ((A) < (B))) ? (A) : (B))
#define OBEY(VAR, PLACE, FOLLOW) {					\
  if (VAR##_at == first) {						\
    VAR##_at = 0;							\
    if (PLACE != VAR##_ask) { PLACE = VAR##_ask; FOLLOW }		\
  }									\
}
#define SLIT_FOLLOWS  center = (pos_bg - pos_ag) / 2;  gap = pos_bg + pos_ag;
#define BLADES_FOLLOW pos_ag = gap / 2 - center;  pos_bg = gap / 2 + center;

/*
 * Take the puts of an axis in the order of their times: all four targets
 * change, or none does. A put of the target in force asks for nothing.
 */
#define TAKE_ORDER(AXIS, LOW, HIGH, CENTER, GAP, NAME) {		\
  TAKE_ALL (LOW, HIGH, CENTER, GAP);					\
  pos_ag = LOW##_set;     pos_bg = HIGH##_set;				\
  center = CENTER##_set;  gap = GAP##_set;				\
  if (!STOP_SEEN) {							\
    while (LOW##_at || HIGH##_at || CENTER##_at || GAP##_at) {		\
      first = EARLIER (LOW##_at, HIGH##_at);				\
      first = EARLIER (first, CENTER##_at);				\
      first = EARLIER (first, GAP##_at);				\
      OBEY (LOW, pos_ag, SLIT_FOLLOWS);					\
      OBEY (HIGH, pos_bg, SLIT_FOLLOWS);				\
      OBEY (CENTER, center, BLADES_FOLLOW);				\
      OBEY (GAP, gap, BLADES_FOLLOW);					\
    }									\
  }									\
  if (pos_ag != LOW##_set || pos_bg != HIGH##_set			\
  ||  center != CENTER##_set || gap != GAP##_set) {			\
    if (AXIS##_state == TARGET_LOST) {					\
      refused = ERROR_COMM_ERROR;					\
      PVPUTSTR (errMsg, NAME " origin or limits not read");		\
      /* puts that go on keep idle from its own poll */			\
      PVPUT (locate, 1);						\
    } else if (LIMIT_TEST (LOW##_lo, pos_ag, LOW##_hi)			\
           &&  LIMIT_TEST (HIGH##_lo, pos_bg, HIGH##_hi)		\
           &&  LIMIT_TEST (CENTER##_lo, center, CENTER##_hi)		\
           &&  LIMIT_TEST (GAP##_lo, gap, GAP##_hi)) {			\
      ENTER (AXIS, TARGET_ASKED, LOW, HIGH, CENTER, GAP);		\
    } else {								\
      refused = ERROR_SOFT_LIMITS;					\
      PVPUTSTR (errMsg, NAME " soft limits exceeded");			\
    }									\
    PVPUT (error, refused);						\
    if (!refused) PVPUTSTR (errMsg, "no error");			\
  }									\
  SHOW_ALL (AXIS, LOW, HIGH, CENTER, GAP);				\
}

/*
 * Send pos_ag and pos_bg in raw (motor) coordinates, unless a stop came. An
 * order that could not be written stays asked, and is sent later.
 */
#define SEND_MOVE(AXIS, ID, ORIGIN, LOW, HIGH, CENTER, GAP) {		\
  if (!STOP_SEEN) {							\
    pos_a = DIAL_TO_RAW (pos_ag, ORIGIN);				\
    pos_b = DIAL_TO_RAW (pos_bg, ORIGIN);				\
    sprintf (scratch, "M %d %d", pos_a, pos_b);				\
    WRITE_HSC(TMOD_WRITE, ID, scratch);					\
    if (!failed) {							\
      AXIS##_killed = 0;						\
      ENTER (AXIS, TARGET_SENT, LOW, HIGH, CENTER, GAP);		\
    }									\
    epicsThreadSleep(.1); /* wait for move to begin */			\
  }									\
}

/*
 * Read the outer limit and the origin of an axis. Without them neither its
 * position nor its limits are known.
 * An answer that did not come may still come, in front of that to the next
 * question, and the two look alike: the origin would be the outer limit. So
 * one more is asked first, and all is read away until nothing comes.
 * That is not enough for one that comes later than the reads wait, or twice.
 * So the outer limit is asked again after the origin, and has to be the same,
 * and the origin has to be below it. A controller set up otherwise has a slit
 * that cannot open.
 */
#define READ_LIMITS(AXIS, NAME, ID, OUTER, ORIGIN, LOW, HIGH, CENTER, GAP) {	\
  count = 0;								\
  WRITE_READ_HSC(ID, HSC1_OUTER_MOTION_LIMIT);				\
  if (AXIS##_missed && got) {						\
    for (texts = 1; got && texts < STRANGE_TEXTS; texts++) {		\
      s_proc = 1;  PROCESS (s_proc, TMOD_READ);				\
    }									\
    if (got) strcpy (hsc_response, "");					\
    else WRITE_READ_HSC(ID, HSC1_OUTER_MOTION_LIMIT);			\
  }									\
  if (sscanf (hsc_response, "%*s %*s %d", &OUTER) == 1) count++;	\
  if (count) WRITE_READ_HSC(ID, HSC1_ORIGIN_POSITION);			\
  if (count && sscanf (hsc_response, "%*s %*s %d", &ORIGIN) == 1) count++;	\
  if (count == 2) {							\
    WRITE_READ_HSC(ID, HSC1_OUTER_MOTION_LIMIT);			\
    if (sscanf (hsc_response, "%*s %*s %d", &texts) != 1 || texts != OUTER) count = 0;	\
  }									\
  crossed = (count == 2 && ORIGIN >= OUTER);				\
  if (crossed && (!error || error == ERROR_COMM_ERROR)) {		\
    sprintf (scratch, NAME " origin %d >= outer limit %d", ORIGIN, OUTER);	\
    PVPUT (error, ERROR_COMM_ERROR);					\
    PVPUTSTR (errMsg, scratch);						\
  } else if (AXIS##_crossed && error == ERROR_COMM_ERROR) {		\
    PVPUTSTR (errMsg, "origin or limits not read");			\
  }									\
  AXIS##_crossed = crossed;						\
  AXIS##_missed = (count != 2 || crossed);				\
  if (!AXIS##_missed) {							\
    pos_ag = RAW_TO_DIAL(0,     ORIGIN);				\
    pos_bg = RAW_TO_DIAL(OUTER, ORIGIN);				\
    PVPUT (LOW##_lo, pos_ag);   PVPUT (LOW##_hi, pos_bg);		\
    PVPUT (HIGH##_lo, pos_ag);  PVPUT (HIGH##_hi, pos_bg);		\
    /*									\
     * The absolute limits of gap and center. The actual ones also	\
     * depend on the blades, whose own limits trap these cases.		\
     */									\
    MAX(pos_ag, 0.0, dScratch);						\
    PVPUT (GAP##_lo, dScratch);						\
    PVPUT (GAP##_hi, pos_bg + pos_bg);					\
    PVPUT (CENTER##_hi, (pos_bg - pos_ag)/2);				\
    PVPUT (CENTER##_lo, (pos_ag - pos_bg)/2);				\
    ENTER (AXIS, TARGET_STALE, LOW, HIGH, CENTER, GAP);			\
  } else {								\
    DEBUG_PRINT1(5, "Could not read outer limit and origin of %s", ID);	\
  }									\
}

#define REPORT_COMM_ERROR(MSG) {					\
  if (error != ERROR_COMM_ERROR) {					\
    PVPUT (error, ERROR_COMM_ERROR);					\
    PVPUTSTR (errMsg, MSG);						\
  }									\
}

/* an axis gave no position in the last locates: its limits are read again */
#define LOSE(AXIS, AXIS_BUSY, LOW, HIGH, CENTER, GAP) {			\
  AXIS##_silent = 0;							\
  ENTER (AXIS, TARGET_LOST, LOW, HIGH, CENTER, GAP);			\
  REPORT_COMM_ERROR ("position not read");				\
  if (AXIS_BUSY) PVPUT (AXIS_BUSY, MOTOR_IDLE);				\
}


/* 
 * macros to command the HSC-1
 */
#define HSC1_OUTER_MOTION_LIMIT "R 1"
#define HSC1_ORIGIN_POSITION    "R 2"
#define HSC1_MOTOR_A_POSITION   "R 3"
#define HSC1_MOTOR_B_POSITION   "R 4"
#define HSC1_MOTOR_DELAY_CODE   "R 5"
#define HSC1_GEAR_BACKLASH      "R 6"
#define HSC1_CONTROL_WORD       "R 7"

#define HSC1_KILL_MOVEMENT       "K"
#define HSC1_POSITION_INQUIRY    "P"
#define HSC1_CALIBRATE_IMMEDIATE "0 I"


/* 
 * slit state:  xiahsc
 */
ss xiahsc {

  state startup {
    when () {
      xiahscDebug = 0;
      PVPUT (init, 1);		/* need to initialize */
      init_delay = 1.0;		/* time to delay before re-init */
      /*
       * users have requested some mention of the associated serial port name
       * for the future:  Can use change the serial port via this PV?
       */
      strcpy (port, macValueGet("S"));
      pvPut (port);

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

      /* until a position is read, a refused put goes back to this */
      FIRST (l);  FIRST (r);  FIRST (h0);  FIRST (width);
      FIRST (t);  FIRST (b);  FIRST (v0);  FIRST (height);

      PVPUT (enable,       1);
      /* PVPUT (s_tmot,    250); */
      PVPUT (s_tmot,    .250); /* seconds (generic serial used milliseconds) */
      /* last: they wait for a serial record that is slow */
      pvGet (s_ainp);
      pvGet (s_aout);

    } state init
  }

  /* 
   */
  state disable { 
    when (enable) { 
      init_delay = 1.0;
      PVPUT (init, 1);
    } state init
  }

  /*
   * _any_ communications errors will land us here, and we try again until it
   * works. An axis that was read before is asked for its position only: a move
   * that goes on is not stopped. If nothing is known of either axis, the port
   * may never have worked, and all is set up anew.
   * The stop of all motors reaches the other slits on the line too: it is sent
   * for a client, not each time we try again, and init is not put then.
   */
  state comm_error {
    entry { lost_at = timeNow (); }
    when (init) {
      DEBUG_PRINT2 (20, "comm_error: init=%d  failed=%d", init, failed)
      init_delay = 1.0;
      PVPUT (init, 1);
    } state init
    /* an event of stop may be our own 0: a stop owed before it is sent first */
    when ((STOP_SEEN && KILL_DUE)
          || (RECONNECT_DUE
              && h_state == TARGET_LOST && v_state == TARGET_LOST)) {
      init_delay = 1.0;
    } state init
    when (STOP_SEEN && !KILL_DUE) { failed = 0; } state idle
    /* not both axes: the time may end between the two looks at it */
    when (RECONNECT_DUE
          && (h_state != TARGET_LOST || v_state != TARGET_LOST)) {
      failed = 0;
    } state get_readback_positions
    when (KILL_LOOK && delay (KILL_POLL_INTERVAL)) {
      failed = 0;  LOOK_AFTER_KILL (h, hID);
      failed = 0;  LOOK_AFTER_KILL (v, vID);
    } state comm_error
  }

/*  */
  state init {
    when (!enable) {} state disable
    when ( efTest (hID_mon) || efTest (vID_mon) ) {
      /*
         test was:
	 	init && (efTest (hID_mon) || efTest (vID_mon))
	  Why was this test for "init" needed?
       */
      /*
       * configure the serial port parameters
       */
      /*
       * users have requested some mention of the associated serial port name
       * reset it here in case some curious user changed it
       */
      strcpy (port, macValueGet("S"));
      pvPut (port);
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
      OWE_KILL();
      /*
       * verify that the ID strings look OK
       */
      count = 0;
      if (!strcmp (hID, vID)) { 
        PVPUTSTR (errMsg, "H & V IDs must be different");
        count++;
      }
      if (sscanf (hID, "XIAHSC-%c-%d%s", &myChar, &numWords, scratch) != 2) { 
        if (sscanf (hID, "%c-%d%s", &myChar, &numWords, scratch) != 2) { 
	  PVPUTSTR (errMsg, "H ID not a valid HSC ID");
          count++;
        }
      }
      if (sscanf (vID, "XIAHSC-%c-%d%s", &myChar, &numWords, scratch) != 2) { 
        if (sscanf (vID, "%c-%d%s", &myChar, &numWords, scratch) != 2) { 
          PVPUTSTR (errMsg, "V ID not a valid HSC ID");
          count++;
        }
      }
      if (!strlen (hID)) { 
        PVPUTSTR (errMsg, "define H ID string");
        count++;
      }
      if (!strlen (vID)) { 
        PVPUTSTR (errMsg, "define V ID string");
        count++;
      }
      /*
       * could also try to use each ID string
       */
      if (count) { 
        PVPUT (error, ERROR_BAD_ID);
      } else { 
        PVPUT (init, 0);
        /* a communications error ends when the positions are read */
        if (error != ERROR_COMM_ERROR) PVPUTSTR (errMsg, "no error");
      }
      efClear (hID_mon); 
      efClear (vID_mon); 
      /* recheck every 30 seconds for appropriate ID strings */
      init_delay = count ? 30 : 0;	/* a client can put init again at once */
    } state init
    when (!init && delay(0.1)) {   /* start slit initialization */
      PVPUT(hBusy,   MOTOR_IDLE);
      PVPUT(vBusy,   MOTOR_IDLE);
      if (error != ERROR_COMM_ERROR) PVPUT(error, NO_ERROR);
      /*
       * serial port configuration
       */
      /* S_PORT_CONFIG(BAUD_9600, DBIT_7, SBIT_2, PRTY_EVEN, FCTL_NONE); */
      S_PORT_CONFIG(BAUD_9600, DBIT_8, SBIT_1, PRTY_NONE, FCTL_NONE);
      /*
       * asyn record (was generic serial record) configuration
       */
      /* PVPUT (s_idel, LINE_FEED); */
      PVPUTSTR (s_ieos, LINE_FEED);	/* input delimiter is <LF> */
      PVPUT (s_ifmt,  0);	/* ASCII input format */
      PVPUT (s_nrrd,  0);	/* number of characters to read */
      /* PVPUT (s_odel, CARRIAGE_RETURN); */
      PVPUTSTR (s_oeos, CARRIAGE_RETURN);	/* output delim is <CR> */
      PVPUT (s_ofmt, 0);	/* ASCII output format */
      PVPUT (s_tmod,  0);	/* write/read transfer mode */
      PVPUT (s_scan,  SCAN_PASSIVE);	/* serial port is idle */
      /* PVPUT (s_tmot, 250); */
      PVPUT (s_tmot, .250);	/* timeout in 1/4 second */

      while (pvGetQ (stop)) { if (stop) OWE_KILL(); }
      pvGet (stop);
      if (stop) OWE_KILL();
      PVPUT (stop, STOP_IDLE);
      while (pvGetQ (stop)) { if (stop) OWE_KILL(); }

      h_silent = v_silent = 0;
      DROP_ALL (l, r, h0, width);
      DROP_ALL (b, t, v0, height);
      ENTER (h, TARGET_LOST, l, r, h0, width);
      ENTER (v, TARGET_LOST, b, t, v0, height);
      PVPUT (calibrate, CALIBRATE_DONE);	/* don't reset pos. to zero */

      if (efTest (hOrient_mon) || efTest (vOrient_mon)) OWE_KILL();
      efClear (hID_mon);
      efClear (vID_mon);
      efClear (hOrient_mon);
      efClear (vOrient_mon);

      /*
       * Now, everything is initialized
       * stop all the motors and ask where are we
       */
      failed = 0;  /* try this, just to see if communications are working now */
      if (KILL_DUE) KILL_AGAIN();

      PVPUT(locate, 1);  /* update the positions from the controller */

    } state idle
  }

/*  */
  state idle {
    /* user can disable this software */
    when (!enable) {} state disable
    when (failed)  {
      PVPUT(error, ERROR_COMM_ERROR);
      %%sprintf (pVar->scratch, "communications error: %d", pVar->failed);
      PVPUTSTR (errMsg, scratch);
    } state comm_error
    when (efTest (hID_mon)     || efTest (vID_mon)
      ||  efTest (hOrient_mon) || efTest (vOrient_mon)) {
      /* init may wait for a good ID, and takes no stop */
      KILL_ALL();
      PVPUT (hBusy, MOTOR_IDLE);
      PVPUT (vBusy, MOTOR_IDLE);
    } state init

    /* user can re-initialize this program */
    when (init) { init_delay = 1; PVPUT (init, 1); } state init

    when (STOP_SEEN) { 
      /*
       * user can stop the motors
       */
      count = 0;
      while (pvGetQ (stop)) {
        if (stop) { ++count;  voided = putTime (pvTimeStamp (stop)); }
      }
      if (count) {
        /* a 1 put over a 1 is a stop too, and only the record's time shows it */
        pvGet (stop);
        if (stop) voided = putTime (pvTimeStamp (stop));
        /* back at once: only a change of stop is seen, and each counts */
        PVPUT (stop, STOP_IDLE);
        OWE_KILL();
        SEND_KILL();
        /* nothing asked before the stop is sent after it */
        STOP_ORDERS (h, l, r, h0, width);
        STOP_ORDERS (v, b, t, v0, height);
        if (calibrate) {
          pvGet (calibrate);	/* a second one over a 1 posts nothing */
          if (IS_VOID (putTime (pvTimeStamp (calibrate)))) PVPUT (calibrate, CALIBRATE_DONE);
        }
        epicsThreadSleep(.1);	/* wait for the stop to happen */
        if (kill_due) PVPUT (init, 1);	/* init sends it until it is written */
        PVPUT(locate, 1);  /* update the positions from the controller */
      }
    } state idle

    when ( calibrate ) {
      /*
       * user requested a device calibration
       * ASSUME the user has closed the slits down
       * all the way.
       */
      zero_at = putTime (pvTimeStamp (calibrate));	/* a client may take it back */
      WRITE_HSC(TMOD_WRITE, "ALL", HSC1_CALIBRATE_IMMEDIATE)  
      if (!failed) {		/* else it is still to be sent */
        voided = zero_at;	/* at once, and below what is asked meanwhile */
        VOID_ORDERS (h, l, r, h0, width);
        VOID_ORDERS (v, b, t, v0, height);
      }
      epicsThreadSleep(.1);  /* wait for it to happen */
      if (!failed) {
        /* one asked meanwhile is done too, and only the record's time shows it */
        pvGet (calibrate);
        if (calibrate) voided = putTime (pvTimeStamp (calibrate));
        PVPUT (calibrate, CALIBRATE_DONE);	/* OK, we're done here */
        /* what was asked before is in the old coordinates */
        VOID_ORDERS (h, l, r, h0, width);
        VOID_ORDERS (v, b, t, v0, height);
        PVPUT(locate, 1);  /* update the positions from the controller */
      }
    } state idle

    /*
     * target value has changed
     */
    when ((ASKED (l, r, h0, width) && h_state != TARGET_STALE)
      ||  (ASKED (b, t, v0, height) && v_state != TARGET_STALE)) {
    } state premove

    /*
     * send a MOVE command to HSC
     *  wait just a skosh before processing
     */
    when ( (h_state == TARGET_ASKED || v_state == TARGET_ASKED)
    &&     delay (MOVE_HESITATION)) {
      if (h_state == TARGET_ASKED) { 
        if (hBusy) { 		/* allow an active move to be interrupted */
          WRITE_HSC(TMOD_WRITE, hID, HSC1_KILL_MOVEMENT); /* stop this axis only */
          epicsThreadSleep(.1);	/* wait for it to happen */
        } else {
          PVPUT (hBusy, MOTOR_BUSY);	/* tell the world we are busy */
        }
        if (hOrient == ORIENT_LEFT_RIGHT) { 
          pos_ag = l_set;  pos_bg = r_set;
        } else { 
          pos_ag = r_set;  pos_bg = l_set;
        }
        SEND_MOVE (h, hID, hOrigin, l, r, h0, width);
      }
      if (v_state == TARGET_ASKED) { 
        if (vBusy) {  		/* allow an active move to be interrupted */
          WRITE_HSC(TMOD_WRITE, vID, HSC1_KILL_MOVEMENT); /* stop this axis only */
          epicsThreadSleep(.1); /* wait for it to happen */
        } else {
          PVPUT (vBusy, MOTOR_BUSY);	/* tell the world we are busy */
        }
        if (vOrient == ORIENT_TOP_BOTTOM) { 
          pos_ag = t_set;  pos_bg = b_set;
        } else { 
          pos_ag = b_set;  pos_bg = t_set;
        }
        SEND_MOVE (v, vID, vOrigin, b, t, v0, height);
      }
      PVPUT (locate, 1);		/* expect a readback */
    } state idle

    /* not while a move waits: each pass would begin its hesitation anew */
    when (locate && h_state != TARGET_ASKED && v_state != TARGET_ASKED) {
      /*
       * user can request device to resend coordinates
       */
      /***
       *** additional feature requested by users:
       ***  reset the name of the serial port here
       ***  in case some curious user changed it
       ***/
      strcpy (port, macValueGet("S"));
      pvPut (port);
      PVPUT (locate, 0);
    } state get_readback_positions

    when ((hBusy || vBusy || h_state == TARGET_STALE || v_state == TARGET_STALE)
    &&    delay (MOVING_POLL_INTERVAL)) { 
      PVPUT (locate, 1);		/* signal for a position update */
    } state idle
    when (delay (IDLE_POLL_INTERVAL)) { 
      PVPUT (locate, 1);		/* signal for a position update */
    } state idle

  }

/*  */
  state get_readback_positions {
    when (!enable) {} state disable
    when ( ) {
      if (!hBusy && !vBusy) {	/* the reads may wait: not beside a move */
        if (h_state == TARGET_LOST)
          READ_LIMITS (h, "H", hID, hOuterLimit, hOrigin, l, r, h0, width);
        if (v_state == TARGET_LOST)
          READ_LIMITS (v, "V", vID, vOuterLimit, vOrigin, b, t, v0, height);
      }
      if (h_state == TARGET_LOST) LOOK_AFTER_KILL (h, hID);
      if (v_state == TARGET_LOST) LOOK_AFTER_KILL (v, vID);
      if (!error && (h_state == TARGET_LOST || v_state == TARGET_LOST))
        REPORT_COMM_ERROR ("origin or limits not read");

      /*
       * horizontal axis
       */
      h_valid = 0;
      if (h_state != TARGET_LOST) {
        WRITE_READ_HSC(hID, HSC1_POSITION_INQUIRY);
        h_valid = validateResponse(hsc_command, hsc_response);
        h_silent++;
      }
      DEBUG_PRINT1(2, "validateResponse (H): %i", h_valid);
      if (h_valid) {
      	if (sscanf (hsc_response, "%*s %*s %d %d", &pos_a, &pos_b) == 2) {
      	  pos_ag = RAW_TO_DIAL(pos_a, hOrigin);
      	  pos_bg = RAW_TO_DIAL(pos_b, hOrigin);
      	  /* C defect: took them, the gap and center readbacks and the
      	   * targets from the readback monitors after the puts, so a late echo
      	   * of an earlier locate's put replaced this reading. A client's *_RB
      	   * write inside the locate, which C took too, is dropped. The monitors
      	   * only guard the puts. */
      	  if (hOrient == ORIENT_LEFT_RIGHT) {
      	    l_old = pos_ag;   r_old = pos_bg;
      	    if (pos_ag != l_RB) { PVPUT (l_RB, pos_ag) };
      	    if (pos_bg != r_RB) { PVPUT (r_RB, pos_bg) };
      	  } else {
      	    r_old = pos_ag;   l_old = pos_bg;
      	    if (pos_ag != r_RB) { PVPUT (r_RB, pos_ag) };
      	    if (pos_bg != l_RB) { PVPUT (l_RB, pos_bg) };
      	  }
      	  h0_old = (r_old-l_old)/2; width_old = l_old+r_old;
      	  h_silent = 0;
      	  h_killed = 0;
      	  /*
	   * also, update width and center readbacks
	   */
      	  PVPUT (width_RB, width_old);
      	  PVPUT (h0_RB, h0_old);
	  /* an order that waits to be sent keeps it busy */
	  if (hBusy && h_state != TARGET_ASKED) PVPUT (hBusy, MOTOR_IDLE);
      	  TARGETS_READ (h, l, r, h0, width);
      	} else
      	  if (sscanf (hsc_response, "%*s %*s %s", scratch) == 1) {
      	    DEBUG_PRINT3(5, "axis=%s, command=<%s>, response=%s", "H", hsc_command, hsc_response);
	    if (!strcmp (scratch, "BUSY;")) {
	      h_silent = 0;
	      if (!hBusy) PVPUT (hBusy, MOTOR_BUSY);
	      STILL_MOVES (h, hID);
	    } else {
      	      DEBUG_PRINT1(20, "could not understand %s", hsc_response);
	    }
	  }
      } else {
        DEBUG_PRINT1(2, "incorrect response:  %s", hsc_response);
      }

      /*
       * vertical axis
       */
      v_valid = 0;
      if (v_state != TARGET_LOST) {
        WRITE_READ_HSC(vID, HSC1_POSITION_INQUIRY);
        v_valid = validateResponse(hsc_command, hsc_response);
        v_silent++;
      }
      DEBUG_PRINT1(2, "validateResponse (V): %i", v_valid);
      if (v_valid) {      
      	if (sscanf (hsc_response, "%*s %*s %d %d", &pos_a, &pos_b) == 2) {
      	  pos_ag = RAW_TO_DIAL(pos_a, vOrigin);
      	  pos_bg = RAW_TO_DIAL(pos_b, vOrigin);
      	  /* C defect: as for H. */
      	  if (vOrient == ORIENT_TOP_BOTTOM) {
      	    t_old = pos_ag;   b_old = pos_bg;
      	    if (pos_ag != t_RB) { PVPUT (t_RB, pos_ag) };
      	    if (pos_bg != b_RB) { PVPUT (b_RB, pos_bg) };
      	  } else {
      	    b_old = pos_ag;   t_old = pos_bg;
      	    if (pos_ag != b_RB) { PVPUT (b_RB, pos_ag) };
      	    if (pos_bg != t_RB) { PVPUT (t_RB, pos_bg) };
      	  }
      	  v0_old = (t_old-b_old)/2; height_old = t_old+b_old;
      	  v_silent = 0;
      	  v_killed = 0;
      	  /*
	   * also, update height and center readbacks
	   */
      	  PVPUT (height_RB, height_old);
      	  PVPUT (v0_RB, v0_old);
	  /* an order that waits to be sent keeps it busy */
	  if (vBusy && v_state != TARGET_ASKED) PVPUT (vBusy, MOTOR_IDLE);
      	  TARGETS_READ (v, b, t, v0, height);
      	} else
      	  if (sscanf (hsc_response, "%*s %*s %s", scratch) == 1) {
      	    DEBUG_PRINT3(5, "axis=%s, command=<%s>, response=%s", "V", hsc_command, hsc_response);
	    if (!strcmp (scratch, "BUSY;")) {
	      v_silent = 0;
	      if (!vBusy) PVPUT (vBusy, MOTOR_BUSY);
	      STILL_MOVES (v, vID);
	    } else {
      	      DEBUG_PRINT1(20, "could not understand %s", hsc_response);
	    }
	  }
      } else {
          DEBUG_PRINT1(2, "incorrect response:  %s", hsc_response);
      }

      if (h_silent >= SILENT_LOCATES) LOSE (h, hBusy, l, r, h0, width);
      if (v_silent >= SILENT_LOCATES) LOSE (v, vBusy, b, t, v0, height);
      if (error == ERROR_COMM_ERROR && !failed
      &&  h_state > TARGET_STALE && v_state > TARGET_STALE) {
        PVPUT (error, NO_ERROR);
        PVPUTSTR (errMsg, "no error");
      }

    } state idle
  }

/*  */
  state premove { 
    when () { 
      refused = NO_ERROR;
      if (ASKED (l, r, h0, width) && h_state != TARGET_STALE)
        TAKE_ORDER (h, l, r, h0, width, "H");
      if (ASKED (b, t, v0, height) && v_state != TARGET_STALE)
        TAKE_ORDER (v, b, t, v0, height, "V");
    } state idle
  }

}
