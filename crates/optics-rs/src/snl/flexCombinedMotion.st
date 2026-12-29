program flexCombinedMotion("name=flexCombinedMotion,P=xxx:,M=m1,C=cap1,FM=pi:c0:m1,CM=nf:c0:m1")

/* Turn on run-time debug messages */
option +d;
/* Make the generated code reentrant */
option +r;
/* Suppress SNC warnings */
/*option -w;*/

#include "seqPVmacros.h"

#define EVENT_QUEUE 100

/* EvFlag, with every event queued for pvGetQ */
#define EvQueue(_VAR_) ; \
  monitor _VAR_; \
  evflag _VAR_##_mon; \
  syncq _VAR_ to _VAR_##_mon EVENT_QUEUE

%%#include <math.h>

%{
/* A time stamp in seconds; 0 for a record not processed since its IOC started. */
static double secs(epicsTimeStamp stamp)
{
  return(stamp.secPastEpoch + 1.e-9*stamp.nsec);
}
}%

char* SNLtaskName;
double last_set_point;
double new_set_point;
double dist_calc;
double upper;
double lower;
double coarse_disp;
double fine_pos;
double fine_home;
double pos_error;
double act_db;
int coarse_moves;
int coarse_seen;
int coarse_limit;
int stop_new;
int stop_answers;
int pos_looks;
int homing;
int axis_open[2];
int lost;
double set_point_time;
double stop_time;
double asked_set_point;
double asked_time;
double known_time;
int answered;
int is_new;
evflag asked;    /* a set point was put */
evflag known;    /* resetBusy is to look at the set point's record */
char* stopName;
char* setPointName;

/* The axes, as axisOpen takes them */
#define FINE 0
#define COARSE 1
double axis_put[2];
assign axis_put to {"{P}{FM}.VAL", "{P}{CM}.RLV"};
short dmov[2];
assign dmov to {"{P}{FM}.DMOV", "{P}{CM}.DMOV"};
monitor dmov;

/* */
PV(int,     debug_flag,      "{P}{M}:debug.VAL",         Monitor);
PV(double,  set_point,       "{P}{M}:setPoint.VAL",      EvQueue);
PV(double,  set_point_now,   "{P}{M}:setPoint",          NoMon);
PV(double,  mode,            "{P}{M}:mode.VAL",          Monitor);
PV(double,  deadband,        "{P}{M}:deadband.VAL",      Monitor);
PV(double,  retries,         "{P}{M}:retries.VAL",       NoMon);
PV(double,  max_retries,     "{P}{M}:maxRetries.VAL",    Monitor);
PV(double,  pos,             "{P}{C}:pos",               NoMon);
PV(double,  fine_rbv,        "{P}{FM}.RBV",              Monitor);
PV(double,  coarse_rel,      "{P}{CM}.RLV",              EvQueue);
PV(double,  coarse_rbv,      "{P}{CM}.RBV",              Monitor);
PV(double,  coarse_mres,     "{P}{CM}.MRES",             Monitor);
PV(short,   coarse_stop_put, "{P}{CM}.STOP",             NoMon);
PV(short,   coarse_lvio,     "{P}{CM}.LVIO",             NoMon);
PV(short,   coarse_hls,      "{P}{CM}.HLS",              NoMon);
PV(short,   coarse_lls,      "{P}{CM}.LLS",              NoMon);
PV(double,  upper_limit,     "{P}{M}:upperLimit.VAL",    Monitor);
PV(double,  home_pos,        "{P}{M}:homePos.VAL",       Monitor);
PV(double,  lower_limit,     "{P}{M}:lowerLimit.VAL",    Monitor);
PV(short,   stop,            "{P}{M}:stop.VAL",          EvQueue);
PV(short,   stop_put,        "{P}{M}:stop",              NoMon);
/*PV(short,   reset_busy_put,  "{P}{M}:resetBusy.PROC",    NoMon);*/
PV(short,   busy_put,        "{P}{M}:busy.VAL",          NoMon);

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
/* C defect fixed: C sends an axis also a target that is not a number. */
#define SENDABLE(target) ((target) - (target) == 0.)

/* Whether a get has told anything, if only that the record may not be read. */
#define ANSWERED(status) ((status) != pvStatDISCONN && (status) != pvStatTIMEOUT)

/* Asks the sensor and the fine axis, as a monitored value may be from before a loss. A get
** that fails leaves the variable and its alarm as they are, so the last position goes first. */
void askPos(void)
{
  pvGetCancel(pos);
  pvGetCancel(fine_rbv);
  pos = 0./0.;
  pvGet(pos, ASYNC);
  pvGet(fine_rbv, ASYNC);
}

int posAnswered(void)
{
  return pvGetComplete(pos) && pvGetComplete(fine_rbv);
}

/* Whether the last get of the position has brought one: a number, without an alarm
** that says the sensor could not be read, and with INVALID only one that comes with a new
** value: a limit, a simulation, an output not written. Under any other the record may keep
** the last. */
int posRead(void)
{
  return posAnswered()
      && pvStatus(fine_rbv) >= pvStatOK
      && pvConnected(axis_put[FINE])
      && pvSeverity(pos) != pvSevrERROR
      && pvStatus(pos) != pvStatREAD
      && pvStatus(pos) != pvStatCOMM
      && pvStatus(pos) != pvStatTIMEOUT
      && (pvSeverity(pos) != pvSevrINVALID
          || pvStatus(pos) == pvStatHIHI
          || pvStatus(pos) == pvStatHIGH
          || pvStatus(pos) == pvStatLOLO
          || pvStatus(pos) == pvStatLOW
          || pvStatus(pos) == pvStatSIMM
          || pvStatus(pos) == pvStatWRITE)
      && SENDABLE(pos);
}

/* A stop pressed since the last call, at stop_time. A 0 releases the button, and
** the press of stop_time itself has been served by resetStopRecord. */
int stopPressed(void)
{
  int pressed;

  pressed = 0;
  while (pvGetQ(stop))
  {
    if (stop && secs(pvTimeStamp(stop)) != stop_time)
    {
      pressed = 1;
      stop_time = secs(pvTimeStamp(stop));
    }
  }
  return pressed;
}

/* Read the stop record, as a press on a stop that still stands at 1 posts nothing;
** false when its IOC gives no answer. */
int readStop(void)
{
  int status;

  status = pvGet(stop_put, SYNC);
  if (status == pvStatOK && stop_put && secs(pvTimeStamp(stop_put)) != stop_time)
  {
    stop_new = 1;
    stop_time = secs(pvTimeStamp(stop_put));
  }
  return ANSWERED(status);
}

/* Whether stop was pressed once more while it still stands at 1. */
int stopPressedAgain(void)
{
  stop_new = stopPressed();
  readStop();
  return stop_new;
}

/* Put the stop record back to 0, unless it shows a press that has not been served. None
** comes between the get and the put; in another IOC it cannot be held off. The answer to
** the second get shows that the put has arrived; false when there is none.
** C defect fixed: C knew the first press only, and served a set point put
** between the two. */
int resetStopRecord(void)
{
  int answers;

  stop_new = stopPressed();
  {
    %{dbScanLockGuard held(stopName);}%
    answers = readStop();
    if (answers && !stop_new)
    {
      stop_put = 0;
      pvPut(stop_put);
      answers = readStop();
    }
  }
  return answers;
}

/* Send the coarse motor STOP. A put that is lost with its circuit is not told: the answer
** to the get behind it shows that it has arrived. Unless the answer to the program's own
** put tells the end, DMOV is asked for behind it. Without a move of the program no RLV is
** its own. */
void sendStop(void)
{
  if (!axis_open[COARSE])
  {
    axis_put[COARSE] = 0./0.;
    coarse_seen = 1;
  }
  if (axis_open[COARSE] != 1)
    axis_open[COARSE] = 2;
  pvGetCancel(coarse_stop_put);
  coarse_stop_put = 1;
  if (pvPut(coarse_stop_put) == pvStatOK)
  {
    coarse_stop_put = -1;
    pvGet(coarse_stop_put, ASYNC);
  }
  else
    coarse_stop_put = -1;
}

int stopLost(void)
{
  return pvGetComplete(coarse_stop_put) && coarse_stop_put == -1
         && pvStatus(coarse_stop_put) != pvStatERROR;
}

/* Send an axis to a target. */
void moveAxis(int i, double target)
{
  axis_put[i] = target;
  pvPut(axis_put[i], ASYNC);
  axis_open[i] = 1;
}

/* Whether a move of the program may still be under way. Only the axis tells its end: by the
** answer to the put, and when that is lost with its circuit (2), by DMOV asked on the next (3).
** While DMOV may not be read, its next event is waited for. */
int axisOpen(int i)
{
  if (axis_open[i] == 1 && pvPutComplete(axis_put[i]))
  {
    axis_open[i] = 0;
    if (pvStatus(axis_put[i]) == pvStatDISCONN)
    {
      axis_open[i] = 2;
      lost = 1;
    }
  }
  if (axis_open[i] == 3 && pvGetComplete(dmov[i]))
  {
    if (pvStatus(dmov[i]) == pvStatDISCONN)
      axis_open[i] = 2;
    else if (dmov[i] == 1 && pvStatus(dmov[i]) != pvStatERROR)
      axis_open[i] = 0;
    pvGetCancel(dmov[i]);
  }
  if (axis_open[i] == 2 && pvConnected(dmov[i]))
  {
    axis_open[i] = 3;
    pvGetCancel(dmov[i]);
    pvGet(dmov[i], ASYNC);
  }
  return axis_open[i];
}

/* Whether since the last call the motor has taken an RLV that may be the program's
** own, and the put of that is still open. The program knows its own by the value;
** once it has seen that, an RLV of another value is another client's. */
int coarseBegun(void)
{
  int begun;

  begun = 0;
  while (pvGetQ(coarse_rel))
  {
    if (coarse_rel == axis_put[COARSE] || !coarse_seen)
      begun = 1;
    if (coarse_rel == axis_put[COARSE])
      coarse_seen = 1;
  }
  return begun && axisOpen(COARSE);
}

/* Take the next event of the set point's record; false when it brings no value, as the
** record may not be read. The order of the puts holds busy at 1 in resetBusy until idle
** has a new one, and gives idle no older set point under the new stamp. */
int newSetPoint(int request)
{
  double last;

  last = set_point;
  answered = pvGetQ(set_point);
  if (!answered)
    return 0;
  is_new = set_point != last || secs(pvTimeStamp(set_point)) != known_time;
  if (is_new && request)
  {
    asked_set_point = set_point;
    asked_time = secs(pvTimeStamp(set_point));
    efSet(asked);
  }
  known_time = secs(pvTimeStamp(set_point));
  efSet(known);
  return 1;
}

ss combinedMotionMain
{

  state init
  {
    when ( pvConnectCount() == pvAssignCount() )
    {
      /* C defect fixed: C never assigned SNLtaskName, which the
      ** DEBUG_PRINT/DEBUG_PRINT1 header prints with %s. */
      SNLtaskName = macValueGet("name");
      DEBUG_PRINT(3, "init -> resetStop\n");
      /* Initialize last_set_point to an unlikely-to-be-used value */
      last_set_point = -314159.26;
      /* Only respond to changes in the set point after the program is running.
         This does mean it is possible for the readback and set point to be out of sync. */
      efClear(asked);
      setPointName = pvName(set_point_now);
      /* C defect fixed: C left stop at 1 where it was pressed before, and no
      ** press posts it then, and busy at 1 for the set point it ignores. */
      stopName = pvName(stop_put);
      stopPressedAgain();
    } state resetStop
  }

  state idle
  {
    when ( efTest(stop_mon) && stopPressed() )
    {
      DEBUG_PRINT(3, "idle -> abort");
    } state abort

    when ( efTestAndClear(asked) )
    {
      set_point_time = asked_time;
      new_set_point = asked_set_point;
      DEBUG_PRINT1(5, "set_point = %f", new_set_point);
      coarse_moves = 0;
      coarse_limit = 0;
      lost = 0;
      PVPUT(retries, 0);
      DEBUG_PRINT(3, "idle -> checkSetPoint");
    } state checkSetPoint

    /* The busy of a set point that is no request. */
    when ( efTest(known) )
    {
      DEBUG_PRINT(3, "idle -> resetBusy: no request");
    } state resetBusy
  }

  state checkSetPoint
  {
    /* C defect fixed: C serves a stop first, and then the set point it was
    ** to stop. */
    when ( set_point_time < stop_time )
    {
      DEBUG_PRINT(3, "checkSetPoint -> resetBusy");
    } state resetBusy

    when ( new_set_point == last_set_point )
    {
      DEBUG_PRINT1(5, "new_set_point = last_set_point = %f", new_set_point);
      /* Also calcDistance when the value doesnt change, since this locks-in the feedback.
         Eventually there could be a lock-in button to do this and this block could go to 
         the idle state instead of calcDistance. */
      DEBUG_PRINT(3, "checkSetPoint -> readPos");
    } state readPos
  
    when ( new_set_point != last_set_point )
    {
      DEBUG_PRINT2(5, "last_set_point = %f ; new_set_point = %f", last_set_point, new_set_point);
      last_set_point = new_set_point;
      DEBUG_PRINT(3, "checkSetPoint -> readPos");
    } state readPos
  }

  /* The only state that reads the sensor, with both axes at the end of their moves. No axis is
  ** sent anywhere until it has given a position; after 5 s of others the set point is given up.
  ** While the sensor or the fine axis is away it waits. After a move that was lost the next
  ** starts anew.
  ** C defect fixed: C goes on with the last position, and sends the same move
  ** again and again. */
  state readPos
  {
    entry
    {
      pos_looks = 0;
      askPos();
    }

    when ( efTest(stop_mon) && stopPressed() )
    {
      DEBUG_PRINT(3, "readPos -> abort");
    } state abort

    when ( lost && efTest(asked) )
    {
      DEBUG_PRINT(3, "readPos -> idle: a new set point after a lost move");
    } state idle

    when ( posRead() )
    {
      DEBUG_PRINT(3, "readPos -> afterMove");
    } state afterMove

    when ( efTest(asked) )
    {
      DEBUG_PRINT(3, "readPos -> idle: a new set point");
    } state idle

    when ( pos_looks == 50 )
    {
      lost = 0;
      DEBUG_PRINT(1, "readPos -> resetBusy: the sensor gives no position");
    } state resetBusy

    when ( delay(0.1) && posAnswered()
           && pvConnected(pos) && pvConnected(fine_rbv) && pvConnected(axis_put[FINE]) )
    {
      if (pvStatus(pos) != pvStatDISCONN && pvStatus(fine_rbv) != pvStatDISCONN)
        pos_looks += 1;
      askPos();
    } state readPos
  }

  state calcDistance
  {
    entry
    {
      /* requested fine position */
      dist_calc = new_set_point - pos + fine_rbv;
      upper = upper_limit;
      lower = lower_limit;
      DEBUG_PRINT3(5, "dist_calc=%f, pos=%f, fine_rbv=%f", dist_calc, pos, fine_rbv);
    }
    
    /* C defect fixed: C looks at stop only in idle and, too late, in
    ** waitCoarse, and goes on with the moves left. */
    when ( efTest(stop_mon) && stopPressed() )
    {
      DEBUG_PRINT(3, "calcDistance -> abort");
    } state abort

    /* A limit that is not a number limits nothing. */
    when ( !SENDABLE(dist_calc) || (mode == 3 && (upper != upper || lower != lower)) )
    {
      DEBUG_PRINT(1, "calcDistance -> resetBusy: a value is not a number");
    } state resetBusy

    when ( mode == 3 )
    {
      /* In fine mode the coarse motor never moves, so the requested move needs to be limited to the fine motor range */
      if ( dist_calc > upper )
      {
        dist_calc = upper;
        DEBUG_PRINT1(5, "dist_calc=%f restricted by upper limit", dist_calc);
      }
      else if (dist_calc < lower )
      {
        dist_calc = lower;
        DEBUG_PRINT1(5, "dist_calc=%f restricted by lower limit", dist_calc);
      }
      DEBUG_PRINT(3, "calcDistance -> moveFine: mode = 3\n");
    } state moveFine
    
    when ( coarse_moves && coarse_moves - 1 >= max_retries && (mode == 2 || (dist_calc >= upper) || (dist_calc <= lower)) )
    {
      DEBUG_PRINT(1, "Max retries reached; Giving up.\n");
      DEBUG_PRINT(3, "calcDistance -> resetBusy\n");
    } state resetBusy

    when ( mode == 2 )
    {
      /* In setup mode the piezo stays parked at the home position */
      DEBUG_PRINT(3, "calcDistance -> homeFine: mode = 2\n");
    } state homeFine
    
    when ( (dist_calc >= upper) || (dist_calc <= lower) )
    {
      DEBUG_PRINT(3, "calcDistance -> homeFine");
      /* do something */
    } state homeFine
  
    when ( (dist_calc < upper) && (dist_calc > lower) )
    {
      DEBUG_PRINT1(5, "dist=%f", dist_calc);
      DEBUG_PRINT(3, "calcDistance -> moveFine");
      /* requested displacement is within the fine motor range */
    } state moveFine

    /* C defect fixed: C stays here for good when a limit is not a number. */
    when ()
    {
      DEBUG_PRINT(1, "calcDistance -> resetBusy: a limit is not a number");
    } state resetBusy
  }

  state homeFine
  {
    entry
    {
      /* Do not allow home to be outside of limits */
      if (home_pos > upper_limit)
      {
        fine_home = upper_limit;
        DEBUG_PRINT(5, "restricting fine home to the upper limit");
      }
      else if (home_pos < lower_limit)
      {
        fine_home = lower_limit;
        DEBUG_PRINT(5, "restricting fine home to the lower limit");
      }
      else
      {
        fine_home = home_pos;
      }
      
      DEBUG_PRINT1(5, "fine_home=%f", fine_home);
    }

    when ( !SENDABLE(fine_home) )
    {
      DEBUG_PRINT(1, "homeFine -> resetBusy: the home is not a number");
    } state resetBusy

    when () 
    {
      homing = 1;
      moveAxis(FINE, fine_home);
      DEBUG_PRINT(3, "homeFine -> waitFine");
    } state waitFine
  } 
  
  state moveCoarse
  {
    entry {
      coarse_disp = dist_calc - fine_home;
    }
    
    when ( efTest(stop_mon) && stopPressed() )
    {
      DEBUG_PRINT(3, "moveCoarse -> abort");
    } state abort

    when ( !SENDABLE(coarse_disp) )
    {
      DEBUG_PRINT(1, "moveCoarse -> resetBusy: the distance is not a number");
    } state resetBusy

    /* C defect fixed: C sends a coarse move past a limit again and again. */
    when ( coarse_disp * coarse_limit > 0 )
    {
      DEBUG_PRINT(3, "moveCoarse -> resetBusy: coarse motor at a limit");
    } state resetBusy

    when ( !pvConnected(axis_put[COARSE]) )
    {
      DEBUG_PRINT(1, "moveCoarse -> coarseAway");
    } state coarseAway

    when ()
    {
      /* C defect fixed: C counts no round that homeFine begins. */
      if (coarse_moves)
        PVPUT(retries, coarse_moves);

      DEBUG_PRINT1(5, "coarse_disp=%f", coarse_disp);

      coarseBegun();
      coarse_seen = 0;
      coarse_limit = 0;
      moveAxis(COARSE, coarse_disp);

      DEBUG_PRINT(3, "moveCoarse -> waitMove");
    } state waitCoarse
  }
  
  state coarseAway
  {
    when ( efTest(stop_mon) && stopPressed() )
    {
      DEBUG_PRINT(3, "coarseAway -> abort");
    } state abort

    when ( efTest(asked) )
    {
      DEBUG_PRINT(3, "coarseAway -> idle: a new set point");
    } state idle

    when ( pvConnected(axis_put[COARSE]) || mode == 3 )
    {
      DEBUG_PRINT(3, "coarseAway -> readPos");
    } state readPos
  }

  state waitCoarse
  {
    when ( efTest(stop_mon) && stopPressed() )
    {
      DEBUG_PRINT(3, "waitMove -> abort");
    } state abort

    /* The move may have arrived with the put that was lost: the next one starts from where
    ** the axes stand then. */
    when ( !axisOpen(COARSE) && lost )
    {
      DEBUG_PRINT(1, "waitMove -> readPos: the coarse motor was away");
    } state readPos

    when ( !axisOpen(COARSE) && dmov[COARSE] == 1 && !lost )
    {
      DEBUG_PRINT(3, "waitMove -> readPos");
      coarse_moves += 1;
      /* One that gives no answer is no limit. */
      coarse_lvio = coarse_hls = coarse_lls = 0;
      pvGet(coarse_lvio, SYNC);
      pvGet(coarse_hls, SYNC);
      pvGet(coarse_lls, SYNC);
      /* The side on which a limit ended this move, or refused it. */
      if (coarse_disp > 0 && (coarse_lvio || coarse_hls))
        coarse_limit = 1;
      else if (coarse_disp < 0 && (coarse_lvio || coarse_lls))
        coarse_limit = -1;
    } state readPos
  }

  state abort
  {
    when ()
    {
      /* stop the coarse motor -- the fine motor should not be moving right now */
      /* C defect fixed: a put with callback waits until the move it is to
      ** stop has ended. */
      coarseBegun();
      sendStop();
      DEBUG_PRINT(3, "abort -> waitStop");
    } state waitStop
  }

  /* The only way on from a stop: the coarse motor has taken it, and both axes have told the end
  ** of their moves. While one of them is away the stop stays owed.
  ** C defects fixed: C goes on after 10 s, or when the coarse motor is away. The program's own
  ** move waits at the motor while another client's put with callback is open, and begins when
  ** the stop has ended that one. It gets a stop of its own, however late. */
  state waitStop
  {
    when ( efTest(coarse_rel_mon) && coarseBegun() )
    {
      DEBUG_PRINT(3, "waitStop -> abort: the move has begun");
    } state abort

    when ( !axisOpen(FINE) && !axisOpen(COARSE) && dmov[COARSE] == 1
           && pvGetComplete(coarse_stop_put) && !stopLost() )
    {
      DEBUG_PRINT(3, "waitStop -> resetStop");
    } state resetStop

    when ( delay(0.1) && (pvConnected(coarse_stop_put) || efTest(stop_mon)) )
    {
    } state stopAgain
  }

  state stopAgain
  {
    when ( stopPressedAgain() )
    {
      DEBUG_PRINT(3, "stopAgain -> abort: pressed again");
    } state abort

    when ()
    {
      if (stopLost())
        sendStop();
    } state waitStop
  }

  state resetStop
  {
    /* C defect fixed: C clears stop_mon after its put, and forgets a stop
    ** pressed in between. */
    /* reset the stop PV -- this should not be necessary */
    entry
    {
      stop_answers = resetStopRecord();
    }

    when ( stop_new )
    {
      DEBUG_PRINT(3, "resetStop -> abort: pressed again");
    } state abort

    when ( !stop_answers )
    {
      DEBUG_PRINT(1, "The stop record gives no answer.");
    } state waitReset

    when ()
    {
      lost = 0;
    } state resetBusy
  }

  /* No axis is sent anywhere while the stop button does not work: a stop left at 1 posts
  ** no further press. */
  state waitReset
  {
    when ( pvConnected(stop_put) && delay(0.1) )
    {
    } state resetStop
  }

  state afterMove
  {
    when ( coarse_moves && !lost && (mode == 1 || mode == 2) )
    {
      DEBUG_PRINT(3, "afterMove -> maybeRetry\n");
    } state maybeRetry

    /* C defect fixed: C stays here for good unless the mode is 0, 1 or 2. */
    when ()
    {
      lost = 0;
      DEBUG_PRINT(3, "afterMove -> calcDistance\n");
      
      /* Go back to calcDistance because New Focus picomotors suck and the motor might still not be within
         the piezo range after one coarse move, if the move is long and the direction is the bad one */
    } state calcDistance
  }

  state maybeRetry
  {
    entry {
      pos_error = new_set_point - pos;
      if (deadband < coarse_mres)
        act_db = coarse_mres;
      else
        act_db = deadband;
      DEBUG_PRINT2(5, "pos_error=%f, deadband=%f", pos_error, act_db);
    }
    
    when ( mode != 1 && mode != 2 )
    {
      DEBUG_PRINT(3, "maybeRetry -> calcDistance: the mode has changed\n");
    } state calcDistance

    when ( coarse_moves - 1 >= max_retries )
    {
      DEBUG_PRINT(1, "Max retries reached; Giving up.\n");
      DEBUG_PRINT(3, "maybeRetry -> resetBusy\n");
    } state resetBusy
    
    when ( fabs(pos_error) > act_db )
    {
      dist_calc = pos_error + fine_home;
      DEBUG_PRINT1(5, "dist_calc=%f", dist_calc);
      DEBUG_PRINT(3, "maybeRetry -> moveCoarse\n");
    } state moveCoarse
    
    when ( mode == 2 )
    {
      /* In setup mode the piezo stays parked at the home position */
      DEBUG_PRINT(3, "maybeRetry -> resetBusy\n");
    } state resetBusy

    when ()
    {
      DEBUG_PRINT(3, "maybeRetry -> calcDistance\n");
      /* Should this go directly to moveFine instead? */
    } state calcDistance
  }
  
  state moveFine
  {
    entry {
      /* Do not recalculate the fine position; it may have been restricted by the limits, and
      ** fine_rbv may have changed since the position was read. */
      fine_pos = dist_calc;
    }
    
    when ( !SENDABLE(fine_pos) )
    {
      DEBUG_PRINT(1, "moveFine -> resetBusy: the position is not a number");
    } state resetBusy

    when ()
    {
      DEBUG_PRINT2(5, "fine_pos=%f, dist=%f", fine_pos, dist_calc);
      homing = 0;
      moveAxis(FINE, fine_pos);
      DEBUG_PRINT(3, "moveFine -> waitFine");
    } state waitFine
  }

  /* C defect fixed: C goes on after 10 s, or when the fine motor is away. */
  state waitFine
  {
    when ( efTest(stop_mon) && stopPressed() )
    {
      DEBUG_PRINT(3, "waitFine -> abort");
    } state abort

    when ( !axisOpen(FINE) && dmov[FINE] == 1 && homing && !lost )
    {
      DEBUG_PRINT(3, "waitFine -> moveCoarse");
    } state moveCoarse

    when ( !axisOpen(FINE) && dmov[FINE] == 1 && (!homing || lost) )
    {
      DEBUG_PRINT(3, "waitFine -> resetBusy");
    } state resetBusy
  }

  /* The only state that puts busy to 0. Both axes have told the end of their moves, or it goes
  ** on from where they stand. */
  state resetBusy
  {
    when ( lost )
    {
      DEBUG_PRINT(1, "resetBusy -> readPos: the fine motor was away");
    } state readPos

    /* A put to a record that is away is lost. */
    when ( pvConnected(set_point_now) && pvConnected(busy_put) )
    {
      int status;

      /* Process the reset-busy calcout */
      /*PVPUT(reset_busy_put, 1);*/
      /* Reset the busy record. C defects fixed: not under a set point that
      ** has come during this move, whose busy it is, and with a put that does
      ** not wait: a set point put with callback holds the record until busy
      ** is 0. None comes between the get and the put, and the event of one that has
      ** come may still be on its way. Without an answer idle comes back here. */
      %{dbScanLockGuard held(setPointName);}%
      efClear(known);
      status = pvGet(set_point_now, SYNC);
      if (!ANSWERED(status))
        efSet(known);
      else if ((status != pvStatOK || secs(pvTimeStamp(set_point_now)) == known_time)
               && !efTest(asked))
      {
        busy_put = 0;
        pvPut(busy_put);
      }

      DEBUG_PRINT(3, "resetBusy -> idle\n");
    } state idle
  }
}

/* The only reader of the set point's events, as a move may outlast the loss of the record. The
** first value after a loss, of the circuit or of the right to read, tells what stands there,
** and is no request.
** C defect fixed: C drives the set point again when its record comes back, and one that was
** put meanwhile. */
ss setPoints
{
  state starts
  {
    when ( efTest(set_point_mon) && newSetPoint(0) )
    {
    } state there
  }

  state there
  {
    when ( efTest(set_point_mon) && newSetPoint(1) )
    {
    } state there

    when ( !answered || (!pvConnected(set_point) && !efTest(set_point_mon)) )
    {
    } state away
  }

  state away
  {
    when ( efTest(set_point_mon) && newSetPoint(0) )
    {
      if (is_new)
        printf("%s: %f was put while it could not be read, no motor is moved\n", pvName(set_point), set_point);
    } state there
  }
}
