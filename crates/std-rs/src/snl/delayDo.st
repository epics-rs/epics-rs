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

/* Clear from a cut of the line to the records until ss activeLine has seen active told again. */
evflag told;
int wasActive;
#define LINE_UP	(efTest(told) && pvConnectCount() == pvAssignCount())

/* An action whose put did not come through, and what is known of the last one. */
int owed;
int answered;
int said;
#define HEARD	(said != pvStatDISCONN && said != pvStatTIMEOUT)
double ranBefore;
%%static double delayDo_seconds(epicsTimeStamp at) { return at.secPastEpoch + 1e-9*at.nsec; }
#define LAST_RUN	delayDo_seconds(pvTimeStamp(doSeqRuns))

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
    /* active calc is currently high */
    when ( efTest(told) && active )
    {
      DEBUG_PRINT(3, "maybeWait -> active\n");
      PVPUTSTR(seqState, "active");
    } state active

    /* active calc was high at some point during standby, but it isn't now 
       -OR- 
       standby was enabled while waiting was in progress */
    when ( efTest(told) && (efTest(active_mon) || resumeWaiting) )
    {
      efClear(active_mon);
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

    /* LINE_UP first: activeLine reads all three inputs before it sets told. */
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
  
    when ()
    {
      DEBUG_PRINT(3, "Processing doSeq\n");
      /* C defect: on to idle whatever became of the put, so one on a line that is cut was lost. */
      said = pvGet(doSeqRuns, SYNC);
      owed = !HEARD;
      if (!owed) {
        ranBefore = LAST_RUN;
        doSeq = 1;
        said = pvPut(doSeq, SYNC);
        answered = HEARD;
      }
    } state actionOver
  }

  state actionOver
  {
    /* enable, standby and active may have changed in the cut: they come first. */
    when ( owed )
    {
      DEBUG_PRINT(3, "action -> waiting\n");
    } state waiting

    when ( answered && pvConnected(seqState) )
    {
      DEBUG_PRINT(3, "action -> idle\n");
      PVPUTSTR(seqState, "idle");
    } state idle

    /* No answer. A put that came through runs doSeq, or has run it since. */
    when ( !answered && LINE_UP )
    {
      said = pvGet(doSeqRuns, SYNC);
      if (HEARD) {
        answered = doSeqRuns || LAST_RUN > ranBefore;
        owed = !answered;
      }
    } state actionOver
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
    } state there
  }

  state gone
  {
    when ( pvConnectCount() == pvAssignCount() && efTestAndClear(active_mon) )
    {
      /* Each sets its event flag: delayDoMain sees all three in its first look. */
      pvGet(enable, SYNC);
      pvGet(standby, SYNC);
      if (wasActive || active) efSet(active_mon);
      efSet(told);
    } state there
  }

  state there
  {
    when ( !pvConnected(active) )
    {
      efClear(told);
      wasActive = efTestAndClear(active_mon) || active;
    } state gone
  }
}
