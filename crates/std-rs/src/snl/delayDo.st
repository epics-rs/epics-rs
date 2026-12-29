program delayDo("name=delayDo,P=xxx:,R=delayDo1")

/* 
    TODO: replace scanning state with something generic
          for s26, a calcout can be used to watch the scan record states
    a string seq could be used for output to make this very general

*/

/* Turn on run-time debug messages */
option +d;
/* Make the generated code reentrant */
option +r;
/* Suppress SNC warnings */
/*option -w;*/

#include "seqPVmacros.h"

char* SNLtaskName;
int resumeWaiting;

PV(int, debug_flag,   "{P}{R}:debug.VAL", Monitor);
PV(short, enable, "{P}{R}:enable.VAL", EvFlag);
PV(int, standby, "{P}{R}:standbyCalc", EvFlag);
PV(int, active, "{P}{R}:activeCalc", EvFlag);
PV(double, delayPeriod, "{P}{R}:delay", Monitor);
PV(int, doSeq, "{P}{R}:doSeq.PROC", NoMon);
PV(string, seqState, "{P}{R}:state", NoMon);
PV(int, doSeqRuns, "{P}{R}:doSeq.PACT", NoMon);
PV(string, stateAt, "{P}{R}:state", EvFlag);

/* Who clears it has active_mon alone: ss activeLine from a cut of the line to the records until
   active is told again, ss delayDoMain while it puts doSeq. */
evflag told;
int wasActive;
/* The same for enable and standby, once every channel is back. */
evflag allTold;
#define LINE_UP	(efTest(allTold) && pvConnectCount() == pvAssignCount())
string shown;

/* An action whose put did not come through, and what is known of the last one. */
int owed;
int said;
#define HEARD	(said != pvStatDISCONN && said != pvStatTIMEOUT)
double ranBefore;
/* C looks at active once: as doSeq is over or, 10 s after its put, as pvPut gives up: givesUp by
   upTime, GIVES_UP_AT by the records' clock, which is ahead of it. C puts it as action begins. */
double givesUp;
double ahead;
#define GIVES_UP_AT	(givesUp + ahead)
int isGivenUp;
/* From before the answer was lost: an activity that was over, and standby as doSeq still ran. */
int wasOver;
int stoodBy;
int stands;
%%static double upTime(void) { return epicsMonotonicGet() / 1e9; }
%%static double delayDo_seconds(epicsTimeStamp at) { return at.secPastEpoch + 1e-9*at.nsec; }
#define LAST_RUN	delayDo_seconds(pvTimeStamp(doSeqRuns))
#define LOOKED_AT	(doSeqRuns || LAST_RUN > GIVES_UP_AT ? GIVES_UP_AT : LAST_RUN)
#define OVER_AT	delayDo_seconds(pvTimeStamp(active))
#define STOOD_AT	delayDo_seconds(pvTimeStamp(standby))
#define STOOD_BY	(STOOD_AT <= LOOKED_AT ? standby : stoodBy)
#define AHEAD	(delayDo_seconds(pvTimeStamp(stateAt)) - upTime())

ss delayDoMain
{

  state init
  {
    when ( pvConnectCount() == pvAssignCount() )
    {
      resumeWaiting = 0; SNLtaskName = macValueGet("name"); /* C: never set, so DEBUG_PRINT passed NULL to %s */
      DEBUG_PRINT(3, "init -> idle\n");
      PVPUTSTR(seqState, "idle");
    } state idle
    
  }

  state disable
  {
    when ( efTest(told) && efTestAndClear(enable_mon) && enable )
    {
      /* Clear active monitors. Only events that occur after reenabling should result in action */
      efClear(active_mon);
      /* C defect: cleared on the way from standby only, so a wait cut short by disable ran doSeq
         after a later standby with no activity in it. */
      resumeWaiting = 0;
      DEBUG_PRINT(3, "disable -> maybeStandby\n");
      /* Don't put the maybeStandby string to the state PV; the state doesn't last long enough */
      /*PVPUTSTR(seqState, "maybeStandby");*/
    } state maybeStandby
  }
  
  state maybeStandby
  {
    when ( standby )
    {
      DEBUG_PRINT(3, "maybeStandby -> standby\n");
      PVPUTSTR(seqState, "standby");
    } state standby

    when ( active )
    {
      DEBUG_PRINT(3, "maybeStandby -> active\n");
      PVPUTSTR(seqState, "active");
    } state active

    when ( ! standby )
    {
      DEBUG_PRINT(3, "maybeStandby -> idle\n");
      PVPUTSTR(seqState, "idle");
    } state idle
  
  }

  state idle 
  {
    when ( efTestAndClear(enable_mon) && !enable )
    {
      DEBUG_PRINT(3, "idle -> disable\n");
      PVPUTSTR(seqState, "disable");
    } state disable
  
    when ( (efTestAndClear(standby_mon) && standby) )
    {
      DEBUG_PRINT(3, "idle -> standby\n");
      PVPUTSTR(seqState, "standby");
    } state standby
  
    when ( efTest(told) && efTestAndClear(active_mon) && active )
    {
      DEBUG_PRINT(3, "idle -> active\n");
      PVPUTSTR(seqState, "active");
    } state active
  
  }

  state standby
  {
    when ( (efTestAndClear(enable_mon) && !enable) )
    {
      DEBUG_PRINT(3, "standby -> disable\n");
      PVPUTSTR(seqState, "disable");
    } state disable
  
    when ( (efTestAndClear(standby_mon) && !standby) )
    {
      DEBUG_PRINT(3, "standby -> maybeWait\n");
      /* Don't put the maybeWait string to the state PV; the state doesn't last long enough */
      /*PVPUTSTR(seqState, "maybeWait");*/
    } state maybeWait
  
  }

  state maybeWait
  {
    /* It lasts while active is missing: what waiting does. */
    when ( efTestAndClear(enable_mon) && !enable )
    {
      owed = 0;
      DEBUG_PRINT(3, "maybeWait -> disable\n");
      PVPUTSTR(seqState, "disable");
    } state disable

    when ( efTestAndClear(standby_mon) && standby )
    {
      owed = 0;
      DEBUG_PRINT(3, "maybeWait -> standby\n");
      PVPUTSTR(seqState, "standby");
    } state standby

    /* active calc is currently high */
    when ( efTest(told) && active )
    {
      owed = 0;
      DEBUG_PRINT(3, "maybeWait -> active\n");
      PVPUTSTR(seqState, "active");
    } state active

    /* active calc was high at some point during standby, but it isn't now 
       -OR- 
       standby was enabled while waiting was in progress */
    when ( efTest(told) && (efTest(active_mon) || resumeWaiting) )
    {
      if (efTestAndClear(active_mon)) owed = 0;
      /* C defect: waited past an activity that began since the first when. */
      if (active) efSet(active_mon);
      DEBUG_PRINT(3, "maybeWait -> waiting\n");
      PVPUTSTR(seqState, "waiting");
    } state waiting

    /* active calc wasn't high during standby. told may be new since the when above. */
    when ( efTest(told) && !resumeWaiting && ! efTest(active_mon) )
    {
      DEBUG_PRINT(3, "maybeWait -> idle\n");
      PVPUTSTR(seqState, "idle");
    } state idle

  }

  state active
  {
    when ( (efTestAndClear(enable_mon) && !enable) )
    {
      DEBUG_PRINT(3, "active -> disable\n");
      PVPUTSTR(seqState, "disable");
    } state disable

    when ( (efTestAndClear(standby_mon) && standby) )
    {
      DEBUG_PRINT(3, "active -> standby\n");
      PVPUTSTR(seqState, "standby");
    } state standby
  
    when ( efTest(told) && efTestAndClear(active_mon) && !active )
    {
      DEBUG_PRINT(3, "active -> waiting\n");
      PVPUTSTR(seqState, "waiting");
    } state waiting
  
  }

  state waiting
  {
    when ( (efTestAndClear(enable_mon) && !enable) )
    {
      DEBUG_PRINT(3, "waiting -> disable\n");
      PVPUTSTR(seqState, "disable");
    } state disable

    when ( (efTestAndClear(standby_mon) && standby) )
    {
      resumeWaiting = 1;
      DEBUG_PRINT(3, "waiting -> standby\n");
      PVPUTSTR(seqState, "standby");
    } state standby

    when ( efTest(told) && efTestAndClear(active_mon) && active )
    {
      DEBUG_PRINT(3, "waiting -> active\n");
      PVPUTSTR(seqState, "active");
    } state active

    /* LINE_UP first: activeLine has all three inputs told before it sets allTold. */
    when ( delay( owed ? 0. : delayPeriod ) && LINE_UP
        && !efTest(enable_mon) && !efTest(standby_mon) && !efTest(active_mon) )
    {
      resumeWaiting = 0;
      DEBUG_PRINT(3, "waiting -> action\n");
      PVPUTSTR(seqState, "action");
    } state action

    exit
    {
      owed = 0;
    }
  }

  state action
  {
  
    when ( efTestAndClear(told) )
    {
      DEBUG_PRINT(3, "Processing doSeq\n");
      /* C defect: on to idle whatever became of the put, so one on a line that is cut was lost. */
      givesUp = upTime() + 10.;
      said = pvGet(doSeqRuns, SYNC);
      /* A disable heard before the put drops the action, in maybeWait. */
      owed = !HEARD || (efTest(enable_mon) && !enable);
      if (!owed) {
        ranBefore = LAST_RUN;
        doSeq = 1;
        said = pvPut(doSeq, SYNC);
      }
      /* With an answer idle looks at both now, as in C. */
      if (!owed && !HEARD) {
        /* On a slow line pvPut gives up behind GIVES_UP_AT. */
        wasOver = 0;
        if (efTestAndClear(active_mon)) {
          wasOver = !active && OVER_AT <= GIVES_UP_AT;
          if (!wasOver) efSet(active_mon);
        }
        stoodBy = STOOD_AT <= GIVES_UP_AT ? standby : !standby;
      }
      efSet(told);
    } state actionOver

    when ()
    {
      owed = 1;
    } state actionOver
  }

  state actionOver
  {
    when ( owed )
    {
      DEBUG_PRINT(3, "action -> maybeWait\n");
      resumeWaiting = 1;
    } state maybeWait

    when ( HEARD )
    {
      DEBUG_PRINT(3, "action -> idle\n");
      PVPUTSTR(seqState, "idle");
    } state idle

    when ()
    {
    } state actionUnheard
  }

  /* No answer. A put that came through runs doSeq, or has run it since. */
  state actionUnheard
  {
    /* A put that was lost is not made up then. */
    when ( efTestAndClear(enable_mon) && !enable )
    {
      DEBUG_PRINT(3, "action -> disable\n");
      PVPUTSTR(seqState, "disable");
    } state disable

    when ( pvConnected(doSeqRuns) && pvConnected(standby) && delay(0.1) )
    {
      /* Its monitor may not have told yet what it is since the cut. */
      said = pvGet(standby, SYNC);
      stands = standby;
      isGivenUp = upTime() >= givesUp;
      if (HEARD) said = pvGet(doSeqRuns, SYNC);
      /* It may have changed before doSeq was over. */
      if (HEARD) said = pvGet(standby, SYNC);
    } state actionKnown
  }

  state actionKnown
  {
    when ( efTestAndClear(enable_mon) && !enable )
    {
      DEBUG_PRINT(3, "action -> disable\n");
      PVPUTSTR(seqState, "disable");
    } state disable

    when ( !HEARD || (doSeqRuns && !isGivenUp) )
    {
      if (HEARD) stoodBy = stands;
    } state actionUnheard

    when ( !doSeqRuns && LAST_RUN <= ranBefore )
    {
      owed = 1;
    } state actionOver

    /* As idle does: a standby keeps the activity for its end. */
    when ( STOOD_BY )
    {
      resumeWaiting = wasOver;
      DEBUG_PRINT(3, "action -> standby\n");
      PVPUTSTR(seqState, "standby");
    } state standby

    when ( efTestAndClear(told) )
    {
      /* As with an answer: an activity that was over by then is nothing. */
      if (efTestAndClear(active_mon) && (active || OVER_AT > LOOKED_AT))
        efSet(active_mon);
      efSet(told);
      DEBUG_PRINT(3, "action -> maybeWait\n");
    } state maybeWait
  }

}

/* A line that comes back tells active anew. In standby that counted as activity (C defect). */
ss activeLine
{
  state start
  {
    /* As in C, what is told first counts as activity. */
    when ( pvConnectCount() == pvAssignCount() && efTest(active_mon) )
    {
      efSet(told);
      efSet(allTold);
    } state there
  }

  state gone
  {
    when ( efTestAndClear(active_mon) )
    {
      wasActive = wasActive || active;
    } state heard
  }

  state heard
  {
    when ( pvConnected(active) )
    {
      if (wasActive) efSet(active_mon);
      efSet(told);
    } state there

    /* From before the cut: active is told once more. */
    when ()
    {
    } state gone
  }

  state there
  {
    when ( !pvConnected(active) && efTestAndClear(told) )
    {
      efClear(allTold);
      wasActive = efTest(active_mon) || active;
    } state gone

    when ( pvConnectCount() != pvAssignCount() && efTestAndClear(allTold) )
    {
    } state there

    when ( !efTest(allTold) && pvConnectCount() == pvAssignCount() )
    {
      /* Each sets its event flag: delayDoMain sees them before LINE_UP. */
      pvGet(enable, SYNC);
      pvGet(standby, SYNC);
      efSet(allTold);
      /* delayDoMain may have put it while its channel was missing, and may put it now. */
      strcpy(shown, "");
      while (strcmp(shown, seqState)) {
        strcpy(shown, seqState);
        pvPut(seqState, SYNC);
      }
    } state there
  }
}

/* The answer to a put of state waits for its FLNK, the event does not. */
ss recordsClock
{
  state listens
  {
    when ( efTestAndClear(stateAt_mon) )
    {
      /* "action" is told again behind a cut, with its old stamp. */
      if (strcmp(stateAt, "action") || AHEAD > ahead) ahead = AHEAD;
    } state listens
  }
}
