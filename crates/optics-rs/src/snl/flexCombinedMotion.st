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
int num_retries;
int coarse_sent;
int coarse_seen;
int coarse_limit;
int stop_looks;
int stop_new;
int stop_answers;
int pos_looks;
double set_point_time;
double stop_time;
char* stopName;

/* */
PV(int,     debug_flag,      "{P}{M}:debug.VAL",         Monitor);
PV(double,  set_point,       "{P}{M}:setPoint.VAL",      EvFlag);
PV(double,  mode,            "{P}{M}:mode.VAL",          Monitor);
PV(double,  deadband,        "{P}{M}:deadband.VAL",      Monitor);
PV(double,  retries,         "{P}{M}:retries.VAL",       NoMon);
PV(double,  max_retries,     "{P}{M}:maxRetries.VAL",    Monitor);
PV(double,  pos,             "{P}{C}:pos",               NoMon);
PV(double,  fine_val_put,    "{P}{FM}.VAL",              NoMon);
PV(double,  fine_rbv,        "{P}{FM}.RBV",              Monitor);
PV(double,  coarse_rel_put,  "{P}{CM}.RLV",              NoMon);
PV(double,  coarse_rel,      "{P}{CM}.RLV",              EvQueue);
PV(double,  coarse_rbv,      "{P}{CM}.RBV",              Monitor);
PV(double,  coarse_mres,     "{P}{CM}.MRES",             Monitor);
PV(short,   coarse_dmov,     "{P}{CM}.DMOV",             EvFlag);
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

/* Asks the sensor. A get that fails leaves the variable and its alarm as they are, so the
** last position goes first. */
void askPos(void)
{
  pos = 0./0.;
  pvGet(pos, ASYNC);
}

/* Whether the last get of the position has brought one: a number, without an alarm
** that says the sensor could not be read, and with INVALID only one that comes with a new
** value: a limit, a simulation, an output not written. Under any other the record may keep
** the last. */
int posRead(void)
{
  return pvGetComplete(pos)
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
  return status != pvStatDISCONN && status != pvStatTIMEOUT;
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
** to the get behind it shows that it has arrived. */
void sendStop(void)
{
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

/* Whether since the last call the motor has taken an RLV that may be the program's
** own, and the put of that is still open. The program knows its own by the value;
** once it has seen that, an RLV of another value is another client's. */
int coarseBegun(void)
{
  int begun;

  begun = 0;
  while (pvGetQ(coarse_rel))
  {
    if (coarse_rel == coarse_rel_put || !coarse_seen)
      begun = 1;
    if (coarse_rel == coarse_rel_put)
      coarse_seen = 1;
  }
  return begun && !pvPutComplete(coarse_rel_put);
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
      efClear(set_point_mon);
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

    when ( efTest(coarse_rel_mon) && coarseBegun() )
    {
      DEBUG_PRINT(3, "idle -> abort: the move has begun");
    } state abort

    when ( efTestAndClear(set_point_mon) )
    {
      DEBUG_PRINT1(5, "set_point = %f", set_point);
      new_set_point = set_point;
      set_point_time = secs(pvTimeStamp(set_point));
      coarse_sent = 0;
      coarse_limit = 0;
      num_retries = 0;
      PVPUT(retries, num_retries);
      DEBUG_PRINT(3, "idle -> checkSetPoint");
    } state checkSetPoint

    /* The stop has been given up, and the move it is for may still begin. */
    when ( !pvPutComplete(coarse_rel_put) )
    {
      DEBUG_PRINT(3, "idle -> waitStop");
    } state waitStop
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

  /* The only state that reads the sensor, and by a get: a monitored value may be from
  ** before the sensor was lost. No axis is sent anywhere until the get has brought a
  ** position; after 5 s without one the set point is given up.
  ** C defect fixed: C goes on with the last position, and sends the same move
  ** again and again. */
  state readPos
  {
    entry
    {
      pos_looks = 0;
      pvGetCancel(pos);
      askPos();
    }

    when ( efTest(stop_mon) && stopPressed() )
    {
      DEBUG_PRINT(3, "readPos -> abort");
    } state abort

    when ( efTest(coarse_rel_mon) && coarseBegun() )
    {
      efSet(set_point_mon);
      DEBUG_PRINT(3, "readPos -> abort: the move has begun");
    } state abort

    when ( coarse_sent && posRead() )
    {
      DEBUG_PRINT(3, "readPos -> afterMove");
    } state afterMove

    when ( !coarse_sent && posRead() )
    {
      DEBUG_PRINT(3, "readPos -> calcDistance");
    } state calcDistance

    when ( efTest(set_point_mon) )
    {
      DEBUG_PRINT(3, "readPos -> idle: a new set point");
    } state idle

    when ( pos_looks == 50 )
    {
      DEBUG_PRINT(1, "readPos -> resetBusy: the sensor is gone, or gives no number");
    } state resetBusy

    when ( delay(0.1) )
    {
      pos_looks += 1;
      if (pvGetComplete(pos))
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
    
    when ( coarse_sent && num_retries >= max_retries && (mode == 2 || (dist_calc >= upper) || (dist_calc <= lower)) )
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

    /* No coarse move goes out behind one that a stop was given up for. */
    when ( !pvPutComplete(coarse_rel_put) )
    {
      efSet(set_point_mon);
      DEBUG_PRINT(3, "homeFine -> waitStop: the last coarse move has not ended");
    } state waitStop

    when ( !SENDABLE(fine_home) )
    {
      DEBUG_PRINT(1, "homeFine -> resetBusy: the home is not a number");
    } state resetBusy

    when () 
    {
      PVPUT(fine_val_put, fine_home);
      DEBUG_PRINT(3, "homeFine -> moveCoarse");
    } state moveCoarse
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

    when ()
    {
      /* C defect fixed: C counts no round that homeFine begins. */
      if (coarse_sent)
      {
        num_retries += 1;
        PVPUT(retries, num_retries);
      }

      DEBUG_PRINT1(5, "coarse_disp=%f", coarse_disp);

      coarseBegun();
      coarse_seen = 0;
      coarse_rel_put = coarse_disp;
      pvPut(coarse_rel_put, ASYNC);
      coarse_sent = 1;

      DEBUG_PRINT(3, "moveCoarse -> waitMove");
    } state waitCoarse
  }
  
  state waitCoarse
  {
    when ( efTest(stop_mon) && stopPressed() )
    {
      DEBUG_PRINT(3, "waitMove -> abort");
    } state abort

    when ( pvPutComplete(coarse_rel_put) && coarse_dmov == 1 )
    {
      DEBUG_PRINT(3, "waitMove -> readPos");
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
      else
        coarse_limit = 0;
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
      stop_looks = 0;
      sendStop();
      DEBUG_PRINT(3, "abort -> waitStop");
    } state waitStop
  }

  /* C defect fixed: the program's own move waits at the motor while another
  ** client's put with callback is open, and begins when the stop has ended that
  ** one. It gets a stop of its own, however late; stop and busy go back to 0
  ** after 10 s all the same, as in C. */
  state waitStop
  {
    when ( efTest(coarse_rel_mon) && coarseBegun() )
    {
      DEBUG_PRINT(3, "waitStop -> abort: the move has begun");
    } state abort

    /* The stop has been given up before: the put has ended, or a set point has come
    ** that the fine axis may do for. */
    when ( stop_looks > 100
           && (pvPutComplete(coarse_rel_put)
               || (efTest(set_point_mon) && secs(pvTimeStamp(set_point)) != set_point_time)) )
    {
      DEBUG_PRINT(3, "waitStop -> idle");
    } state idle

    when ( pvPutComplete(coarse_rel_put) && pvGetComplete(coarse_stop_put)
           && !stopLost() && coarse_dmov == 1 )
    {
      DEBUG_PRINT(3, "waitStop -> resetStop");
    } state resetStop

    when ( delay(0.1) )
    {
    } state stopAgain
  }

  state stopAgain
  {
    when ( stopPressedAgain() )
    {
      DEBUG_PRINT(3, "stopAgain -> abort: pressed again");
    } state abort

    when ( stop_looks == 100 )
    {
      stop_looks += 1;
      DEBUG_PRINT(1, "The coarse motor does not stop.");
    } state resetStop

    when ()
    {
      stop_looks += 1;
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
    } state resetBusy
  }

  /* No axis is sent anywhere while the stop button does not work: a stop left at 1 posts
  ** no further press. */
  state waitReset
  {
    when ( efTest(coarse_rel_mon) && coarseBegun() )
    {
      DEBUG_PRINT(3, "waitReset -> abort: the move has begun");
    } state abort

    when ( pvConnected(stop_put) && delay(0.1) )
    {
    } state resetStop
  }

  state afterMove
  {
    when ( mode == 1 || mode == 2 )
    {
      DEBUG_PRINT(3, "afterMove -> maybeRetry\n");
    } state maybeRetry

    /* C defect fixed: C stays here for good unless the mode is 0, 1 or 2. */
    when ()
    {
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

    when ( num_retries >= max_retries )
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
      /*PVPUT(fine_val_put, fine_pos);*/
      fine_val_put = fine_pos;
      pvPut(fine_val_put, SYNC);
      DEBUG_PRINT(3, "moveFine -> resetBusy");
    } state resetBusy
  }
  
  state resetBusy
  {
    when ()
    {
      /* Process the reset-busy calcout */
      /*PVPUT(reset_busy_put, 1);*/
      /* Reset the busy record. C defects fixed: not under a set point that
      ** has come during this move, whose busy it is, and with a put that does
      ** not wait: a set point put with callback holds the record until busy
      ** is 0. */
      if (!efTest(set_point_mon))
      {
        busy_put = 0;
        pvPut(busy_put);
      }
      
      DEBUG_PRINT(3, "resetBusy -> idle\n");
    } state idle
  }
}
