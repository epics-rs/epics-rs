/*  femto - Femto Amplifier Control
    Calling seqeunce:
        seq &femto,"name=,P=,H=,F=G1=,G2=,G3=,NO="
 
    Where:
        P  = prefix of database and sequencer
        H  = hardware (i.e. fem01)
        F  = functionality (i.e. seq01)
        G1 = PV name for gain bit 0
        G2 = PV name for gain bit 1
        G3 = PV name for gain bit 2
        NE = PV name for noise ctl bit

 */
program femto("name=femto,P=,H=,F=,G1=,G2=,G3=,NO=")

option +d;
option -c;
option +r;
option -w;

%%#include <stdio.h>
%%#include <math.h>
#include "seqPVmacros.h"

#define MIN_GAIN      0
#define MAX_GAIN      15
#define UNUSED_GAIN   7

/* As in seqPVmacros.h, and keeps in unput how a put failed. */
#undef PVPUT
#define PVPUT(_VAR_,_EXPR_)	\
  {				\
    _VAR_ = ( _EXPR_ );		\
    if( pvPut(_VAR_,SYNC) != pvStatOK && pvAssigned(_VAR_) )	\
      unput |= pvStatus(_VAR_) == pvStatDISCONN ||	\
               pvStatus(_VAR_) == pvStatTIMEOUT ? NO_ANSWER : REFUSED;	\
    else took |= BIT_##_VAR_;	\
  }
#define BIT_t0        1
#define BIT_t1        2
#define BIT_t2        4
#define BIT_tx        8
#define BIT_gain      0
#define NO_ANSWER     1
#define REFUSED       2

/* Channels, as links() gives them; one without a name, as "{NO}" may be,
   counts as here. */
#define BITS          15
#define IDX           16
#define HERE(v)       (!pvAssigned(v) || pvConnected(v))
#define READ(v,ch)    (!pvAssigned(v) || pvGet(v,SYNC) == pvStatOK || \
                       unread(pvStatus(v),ch))

PV(int,t0,"{G1}",EvFlag);
PV(int,t1,"{G2}",EvFlag);
PV(int,t2,"{G3}",EvFlag);
PV(int,tx,"{NO}",EvFlag);
PV(double,gain,"{P}{H}{F}gain",NoMon);
PV(int,gainidx,"{P}{H}{F}gainidx",EvFlag);
PV(int,idxNow,"{P}{H}{F}gainidx",NoMon);	/* gainidx as it is now */
PV(int,debug_flag,"{P}{H}{F}debug",EvFlag);

int curgain;
/* femto runs without +s, so a monitor can rewrite gainidx or a bit PV at any
   time. C re-read them between checking and using them, so a value that passed
   a check could index powers[] out of bounds. The state set copies each once
   into these variables, which only it writes, and checks and indexes the copy. */
int req;
int newidx;
int b0;
int b1;
int b2;
int bx;
char msg[256];
char* SNLtaskName;

%%static int powers[] = {5,6,7,8,9,10,11,0,3,4,5,6,7,8,9,0};

/* C defect fixed: C put its own index over whatever gainidx held, so also over
   a request it had yet to take. showIdx(), the one place that writes gainidx,
   goes only over the value the program has seen last, and holds the record
   from that look to the next; in another IOC it cannot be held.
   A request for the index gainidx has brings no event, so a bit changed from
   outside is shown over it, as in C. Their time stamps do not tell which came
   first: the bits' IOC has a clock of its own. */
int idxSeen;       /* -1: what gainidx holds when it comes is no request */
double seenTime;   /* the time stamp of idxSeen */
int idxPut;        /* what showIdx() put and could not look at, or idxSeen */
char *idxName;

/* The amplifier's bits or gainidx may be in an IOC that comes later, or goes
   and comes back.  What gainidx then holds beside the bits is no request: it
   follows them.  A request the program has heard is owed to the bits until
   they have it, or one refuses it, or one that took it is changed by somebody
   else. */
int met;           /* the channels whose coming has been taken account of */
int lost;          /* those that were away since they were read last */
int came;
int heard;         /* gainidx has an event the program could not look at */
int owed;          /* the index the bits have yet to take, -1: none */
int took;          /* the bits that took their part of it */
int unput;
int unsure;        /* the bits may not hold what their variables do */

%{
/* a time stamp in seconds */
static double secs(epicsTimeStamp stamp)
{
    return(stamp.secPastEpoch + 1.e-9*stamp.nsec);
}
}%

int links()
{
    return HERE(t0) | (HERE(t1) << 1) | (HERE(t2) << 2) | (HERE(tx) << 3) |
        (pvConnected(idxNow) << 4) | (pvConnected(gain) << 5);
}

int unmet()
{
    int here = links();
    met &= here;
    took &= here;
    lost |= ~here;
    if( !(here & IDX) && efTest(gainidx_mon) ) heard = 1;
    return here & ~met;
}

/* One that is silent is read again as soon as it answers. */
int unread(int status, int channels)
{
    if( status == pvStatTIMEOUT ) met &= ~channels;
    return 0;
}

int readIdx()
{
    if( !READ(idxNow,IDX) ) return 0;
    lost &= ~IDX;
    return 1;
}

/* A get sets the flag of its bit as an event does. An event that comes behind
   one that failed is news. */
#define READBIT(v)			\
  if( !READ(v,BITS) )			\
  {					\
    efClear(v##_mon);			\
    if( pvStatus(v) >= 0 ) efSet(v##_mon);	\
    return 0;				\
  }					\
  efClear(v##_mon);

int readBits()
{
    unsure = 1;
    READBIT(t0);
    READBIT(t1);
    READBIT(t2);
    READBIT(tx);
    unsure = 0;
    lost &= ~BITS;
    return 1;
}

void sawIdx()
{
    idxSeen = idxPut = idxNow;
    seenTime = secs(pvTimeStamp(idxNow));
    heard = 0;
}

void showIdx(int idx)
{
    %{dbScanLockGuard held(idxName);}%
    if( !(met & IDX) || !readIdx() ) return;
    if( idxNow != idxSeen && idxNow != idxPut ) return;
    idxNow = idx;
    if( pvPut(idxNow) != pvStatOK ) return;
    idxPut = idx;
    if( !readIdx() ) return;
    if( idxNow == idx ) sawIdx();   /* pvPut is OK when it is refused */
    else idxPut = idxSeen;
}

ss femto
{

    state init
    {
        when()
        {
            SNLtaskName = macValueGet("name");

            idxName = pvName(gainidx);
            curgain = -1;
            idxSeen = idxPut = -1;
            heard = 0;
            owed = -1;
            took = 0;
            unsure = 0;
            lost = IDX | BITS;
            met = links();
            efClear(gainidx_mon);
            if( (met & IDX) && readIdx() ) sawIdx();

            /* C defect fixed: a bit that could not be read was one that is off. */
            if( (met & BITS) != BITS || !readBits() ) state idle;

            b0 = t0; b1 = t1; b2 = t2; bx = tx;

            if( (bx+b2+b1+b0) == 0 )
            {
                newidx = 8;   /* most common undefined case 1e3 */
                DEBUG_PRINT(2,"gainidx = default (1e3 since all bits were OFF)");
            }
            else
            {
               /* C: a negative bit is a left shift of a negative int, and a
                  bit past its field overflows the index; both undefined.
                  Such a PV value is refused (MAX_GAIN, reset below). */
               if( b0 < 0 || b1 < 0 || b2 < 0 || bx < 0 || b0 > 15 || b1 > 7 || b2 > 3 || bx > 1 )
               {
                  newidx = MAX_GAIN;
               }
               else
               {
                  newidx = (bx << 3) | (b2 << 2) | (b1 << 1) | b0;
               }
               sprintf(msg,"gainidx = %d",newidx);
               DEBUG_PRINT(2,msg);
            }

            if( newidx >= MAX_GAIN || newidx == UNUSED_GAIN )
            {
                newidx = 6;
                DEBUG_PRINT(4,"resetting gain to 1e11");
            }

            req = newidx;
            showIdx(newidx);
            PVPUT(gain,pow(10,powers[newidx]));
            sprintf(msg,"gainidx = %d",newidx);
            DEBUG_PRINT(2,msg);

            efClear(t0_mon);
            efClear(t1_mon);
            efClear(t2_mon);
            efClear(tx_mon);
            /* C defect: gainidx_mon was cleared here, not before the read above,
               and with it a request made since. */
            efClear(debug_flag_mon);

            DEBUG_PRINT(2,"init complete");
            /* C defect fixed: a bit changed since the read above was put back. */
            if( t0 != b0 || t1 != b1 || t2 != b2 || tx != bx ) state updateGain;
        } state changeGain

    }

    /* A channel has come, at the start or after a loss.  updateGain shows the
       bits and drives nothing. */
    state meet
    {
        when()
        {
            came = unmet();
            met |= came;
            if( (lost & IDX) && (lost & BITS) && !heard && owed < 0 ) idxSeen = -1;
            if( (came & IDX) && readIdx() )
            {
                /* The time stamp is 0 until the record is processed. */
                if( idxSeen >= 0 && idxNow != idxSeen && idxNow != idxPut &&
                    secs(pvTimeStamp(idxNow)) != 0 )
                    efSet(gainidx_mon);   /* put while the program was cut off */
                else
                    sawIdx();
            }
            if( (met & BITS) != BITS || !readBits() ) state idle;
            curgain = -1;
            /* A put without an answer may have been served all the same. */
            newidx = (tx << 3) | (t2 << 2) | (t1 << 1) | t0;
            if( newidx == owed || ((newidx ^ owed) & took) ) owed = -1;
            if( owed >= 0 )
            {
                req = owed;
                showIdx(req);
                state changeGain;
            }
        } state updateGain
    }

    state updateGain
    {
        when( unsure && (met & BITS) == BITS ) {} state meet

        when()
        {
            /* C shifted the bit PVs unchecked, see init */
            b0 = t0; b1 = t1; b2 = t2; bx = tx;
            if( b0 < 0 || b1 < 0 || b2 < 0 || bx < 0 || b0 > 15 || b1 > 7 || b2 > 3 || bx > 1 )
            {
                newidx = MAX_GAIN;
            }
            else
            {
                newidx = (bx << 3) | (b2 << 2) | (b1 << 1) | b0;
            }
            sprintf(msg,"gainidx = %d",newidx);
            DEBUG_PRINT(2,msg);
            if( (newidx ^ owed) & took ) owed = -1;

            if( newidx >= MAX_GAIN || newidx == UNUSED_GAIN )
            {
                newidx = 6;
                DEBUG_PRINT(4,"resetting gain to 1e11");
            }

            /* C defect: the echo of our own bit puts wrote the index back over
               a gainidx request that idle had yet to take. */
            if( newidx != curgain )
            {
                curgain = newidx;
                showIdx(newidx);
            }
            PVPUT(gain,pow(10,powers[newidx]));
            sprintf(msg,"gainidx = %d",newidx);
            DEBUG_PRINT(2,msg);

        } state idle

    }

    state changeGain
    {
        when( owed < 0 && (unmet() & BITS) ) {} state meet

        /* C: until a gain is applied curgain is -1, and the reject clauses
           below index powers[curgain], an out-of-bounds read. A request
           that would be rejected is then dropped: the bits have not come.
           Every clause tests req, the copy taken on entry, never gainidx. */
        when( curgain < MIN_GAIN && ( req < MIN_GAIN || req > MAX_GAIN ||
              req == UNUSED_GAIN || req == MAX_GAIN ) )
        {
            DEBUG_PRINT(2,"Requested gain invalid!");
        } state idle

        when( curgain == req )
        {
            DEBUG_PRINT(2,"No gain change required");
        } state idle

        when( req < MIN_GAIN )
        {
            showIdx(curgain);
            PVPUT(gain,pow(10,powers[curgain]));
            sprintf(msg,"Requested gain (%d) too low!",req);
            DEBUG_PRINT(2,msg);
        } state idle

        when( req > MAX_GAIN )
        {
            showIdx(curgain);
            PVPUT(gain,pow(10,powers[curgain]));
            sprintf(msg,"Requested gain (%d) too high!",req);
            DEBUG_PRINT(2,msg);
        } state idle

        when( req == UNUSED_GAIN || req == MAX_GAIN )
        {
            showIdx(curgain);
            PVPUT(gain,pow(10,powers[curgain]));
            sprintf(msg,"Requested gain (%d) invalid!",req);
            DEBUG_PRINT(2,msg);
        } state idle

        when()
        {
            sprintf(msg,"gain %d selected",req);
            DEBUG_PRINT(2,msg);
            unput = 0;
            took = 0;

            /* 1e5 V/A gain, high speed */
            if( req == 0 )
            {
                PVPUT(t0, 0);
                PVPUT(t1, 0);
                PVPUT(t2, 0);
                PVPUT(tx, 0);
            }

            /* 1e6 V/A gain, high speed */
            if( req == 1 )
            {
                PVPUT(t0, 1);
                PVPUT(t1, 0);
                PVPUT(t2, 0);
                PVPUT(tx, 0);
            }

            /* 1e7 V/A gain, high speed */
            if( req == 2 )
            {
                PVPUT(t0, 0);
                PVPUT(t1, 1);
                PVPUT(t2, 0);
                PVPUT(tx, 0);
            }

            /* 1e8 V/A gain, high speed */
            if( req == 3 )
            {
                PVPUT(t0, 1);
                PVPUT(t1, 1);
                PVPUT(t2, 0);
                PVPUT(tx, 0);
            }

            /* 1e9 V/A gain, high speed */
            if( req == 4 )
            {
                PVPUT(t0, 0);
                PVPUT(t1, 0);
                PVPUT(t2, 1);
                PVPUT(tx, 0);
            }

            /* 1e10 V/A gain, high speed */
            if( req == 5 )
            {
                PVPUT(t0, 1);
                PVPUT(t1, 0);
                PVPUT(t2, 1);
                PVPUT(tx, 0);
            }

            /* 1e11 V/A gain, high speed */
            if( req == 6 )
            {
                PVPUT(t0, 0);
                PVPUT(t1, 1);
                PVPUT(t2, 1);
                PVPUT(tx, 0);
            }

            /* 1e3 V/A gain, low noise */
            if( req == 8 )
            {
                PVPUT(t0, 0);
                PVPUT(t1, 0);
                PVPUT(t2, 0);
                PVPUT(tx, 1);
            }

            /* 1e4 V/A gain, low noise */
            if( req == 9 )
            {
                PVPUT(t0, 1);
                PVPUT(t1, 0);
                PVPUT(t2, 0);
                PVPUT(tx, 1);
            }

            /* 1e5 V/A gain, low noise */
            if( req == 10 )
            {
                PVPUT(t0, 0);
                PVPUT(t1, 1);
                PVPUT(t2, 0);
                PVPUT(tx, 1);
            }

            /* 1e6 V/A gain, low noise */
            if( req == 11 )
            {
                PVPUT(t0, 1);
                PVPUT(t1, 1);
                PVPUT(t2, 0);
                PVPUT(tx, 1);
            }

            /* 1e7 V/A gain, low noise */
            if( req == 12 )
            {
                PVPUT(t0, 0);
                PVPUT(t1, 0);
                PVPUT(t2, 1);
                PVPUT(tx, 1);
            }

            /* 1e8 V/A gain, low noise */
            if( req == 13 )
            {
                PVPUT(t0, 1);
                PVPUT(t1, 0);
                PVPUT(t2, 1);
                PVPUT(tx, 1);
            }

            /* 1e9 V/A gain, low noise */
            if( req == 14 )
            {
                PVPUT(t0, 0);
                PVPUT(t1, 1);
                PVPUT(t2, 1);
                PVPUT(tx, 1);
            }

            /* C defect fixed: bits that were not taken were shown as if. */
            if( unput ) met &= ~BITS;
            if( unput != NO_ANSWER ) owed = -1;
            if( unput & REFUSED )
            {
                curgain = -1;   /* until the bits can be read */
                state idle;
            }

            if( !unput ) unsure = 0;
            curgain = req;
            PVPUT(gain,pow(10,powers[req]));

            /* C defect: clearing the monitors here dropped a request made, or a
               bit changed from outside, while the bits were written.  idle
               clears each one as it takes it. */

        } state idle

    }

    state idle
    {
        when( efTestAndClear(debug_flag_mon) )
        {
            sprintf(msg,"Debug level changed to %d",debug_flag);
            DEBUG_PRINT(1,msg);
        } state idle

        /* C tested the bits first, and updateGain then wrote over the request.
           Behind unmet() it would wait for the end of one no bit answers. */
        when( (met & IDX) && efTestAndClear(gainidx_mon) )
        {
            /* C defect fixed: a request was dropped when the record did not
               answer in time.  meet reads it again. */
            heard = !readIdx();
            if( heard ) state idle;
            /* No request, but gainidx can be read, or written, again. */
            if( idxSeen < 0 || ( idxNow == idxSeen &&
                                 secs(pvTimeStamp(idxNow)) == seenTime ) )
            {
                sawIdx();
                if( owed < 0 && curgain >= MIN_GAIN && idxNow != curgain )
                    showIdx(curgain);
                state idle;
            }
            sawIdx();
            req = idxNow;
            if( req >= MIN_GAIN && req < MAX_GAIN && req != UNUSED_GAIN &&
                ( owed >= 0 || req != curgain ) )
            {
                owed = req;
                took = 0;
            }
            DEBUG_PRINT(2,"gain change");
        } state changeGain

        when( unmet() ) {} state meet

        when( efTestAndClear(tx_mon) || efTestAndClear(t2_mon) ||
              efTestAndClear(t1_mon) || efTestAndClear(t0_mon)
            )
        {
            DEBUG_PRINT(2,"bits changed, updating");
        } state updateGain

        when( delay(.1) ) {} state idle
    }

}
