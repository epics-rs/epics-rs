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

/* Channels, as links() gives them; one without a name, as "{NO}" may be,
   counts as here. */
#define BIT_t0        1
#define BIT_t1        2
#define BIT_t2        4
#define BIT_tx        8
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
   each has taken its part, or one refuses it, or one that took it is changed
   by somebody else.
   A put stays sent for as long as its circuit stands, answered or not, so a
   bit is put again only when the circuit was lost before the bit had shown
   the value or answered. */
int met;           /* the channels whose coming has been taken account of */
int lost;          /* those that were away since they were read last */
int came;
int heard;         /* gainidx has an event the program could not look at */
int owed;          /* the index some bit has yet to take its part of, -1: none */
int due;           /* the bits it has yet to be put to, none of them took it */
int sent;          /* those it has been put to, some of them due again */
int put;           /* what each bit was put last, as an index */
double t0_put;     /* the time stamp its variable had as it was written */
double t1_put;
double t2_put;
double tx_put;
int stamped;       /* the bits that have had a time stamp */
int took;          /* the bits known to have taken what they were put */
int busy;          /* those that have yet to answer it */
int freed;         /* one of them has, and has another part due */
int refused;       /* a bit has refused its part of req */
int turn;          /* the bit whose answer the next one waits for */
int news;          /* a bit has an event */
int off;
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

/* The bits whose variables are at their part of an index. */
int hold(int idx)
{
    return (t0 == (idx & 1)) | ((t1 == ((idx >> 1) & 1)) << 1) |
        ((t2 == ((idx >> 2) & 1)) << 2) | ((tx == ((idx >> 3) & 1)) << 3);
}

void ended(int bit, int status)
{
    busy &= ~bit;
    if( due & bit ) freed = 1;
    if( status >= 0 ) took |= bit & ~due;
    else if( status == pvStatDISCONN ) met &= ~bit;
    else if( !((due | took) & bit) )
    {
        refused = 1;
        owed = -1;
        curgain = -1;   /* until the bits can be read */
        met &= ~BITS;
    }
}

/* A bit that has shown its variable, anew if since its put.  At what it was put
   it has then taken that, though it was due again.  One the request was never
   put to is still put. */
void shows(int bit, int anew)
{
    stamped |= bit;
    if( !anew ) return;
    bit &= sent & hold(put);
    due &= ~bit;
    took |= bit;
}

/* The end of a put sets the flag of its bit as an event does, and the variable
   holds what was written to it: only another time stamp, looked at before the
   variable, tells that the bit has shown it.  It is 0 until the record is
   processed: a bit that had one and has none now is of an IOC started again,
   which has yet to take anything. */
#define STAMP(v) (pvAssigned(v) ? secs(pvTimeStamp(v)) : 0)
#define SHOWN(v) if( STAMP(v) != 0 ) shows(BIT_##v,STAMP(v) != v##_put);

/* Behind a failed get pvStatus() would not be the put's, nor is it that of a
   lost one behind an event: pvPutComplete() tells it anew. */
#define TOLD(v)						\
  if( efTestAndClear(v##_mon) )				\
  {							\
    news = 1;						\
    SHOWN(v)						\
  }							\
  if( (busy & BIT_##v) && ((due & BIT_##v) || pvStatus(v) >= 0) )	\
    for( ;; )						\
    {							\
      stamp = STAMP(v);					\
      if( !pvPutComplete(v) ) break;			\
      end = pvStatus(v);				\
      if( STAMP(v) != stamp ) continue;			\
      SHOWN(v)						\
      ended(BIT_##v,end);				\
      break;						\
    }

/* The one place that takes the events of a bit and the end of its put, in this
   order: a bit that showed the value has it, however its put ends. */
void told()
{
    double stamp;
    int end;

    TOLD(t0);
    TOLD(t1);
    TOLD(t2);
    TOLD(tx);
    if( took == BITS ) owed = -1;
}

/* Always true: it wakes a state at each event of a bit, to be told before the
   next one writes over it.  A clause of its own would begin a delay anew. */
#define ANY_EVENT ( efTest(t0_mon) || efTest(t1_mon) || efTest(t2_mon) || \
                    efTest(tx_mon) || 1 )

int waits()
{
    told();
    return busy & turn;
}

/* A bit that is away, or has yet to answer an older put, stays due.
   An event may write the variable at any time, and pvPut() sends what it
   holds: it is written again behind one that came between. */
#define PUT(v)						\
  if( (due & ~busy & BIT_##v) && HERE(v) )		\
  {							\
    for( ;; )						\
    {							\
      v##_put = STAMP(v);				\
      v = (req & BIT_##v) != 0;				\
      if( STAMP(v) == v##_put ) break;			\
    }							\
    due &= ~BIT_##v;					\
    sent |= BIT_##v;					\
    put = (put & ~BIT_##v) | (req & BIT_##v);		\
    if( !pvAssigned(v) ) took |= BIT_##v;		\
    else						\
    {							\
      end = pvPut(v,ASYNC);				\
      if( end == pvStatOK ) busy |= BIT_##v;		\
      else ended(BIT_##v,end);				\
    }							\
    return BIT_##v;					\
  }

int putNext()
{
    int end;

    PUT(t0);
    PUT(t1);
    PUT(t2);
    PUT(tx);
    return 0;
}

int isFreed()
{
    told();
    return owed >= 0 && freed;
}

int unmet()
{
    int here = links();
    told();
    met &= here;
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
   one that failed is news.
   One that has taken its part and is not there has been changed, and the
   request is over, or its time stamp is gone and its IOC has been started
   again.  Only a get tells that: an event may be older than the put. */
#define READBIT(v)			\
  told();				\
  if( (which & BIT_##v) && !READ(v,BITS) )	\
  {					\
    unsure = 1;				\
    efClear(v##_mon);			\
    SHOWN(v)				\
    if( pvStatus(v) >= 0 ) efSet(v##_mon);	\
    return 0;				\
  }					\
  if( which & BIT_##v )			\
  {					\
    efClear(v##_mon);			\
    SHOWN(v)				\
    if( !(BIT_##v & took & ~hold(put)) ) {}	\
    else if( STAMP(v) != 0 || !(BIT_##v & stamped) ) owed = -1;	\
    else				\
    {					\
      took &= ~BIT_##v;			\
      due |= BIT_##v;			\
      freed = 1;			\
    }					\
  }

int readBits(int which)
{
    READBIT(t0);
    READBIT(t1);
    READBIT(t2);
    READBIT(tx);
    if( which == BITS )
    {
        unsure = 0;
        lost &= ~BITS;
    }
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
            due = sent = put = took = busy = 0;
            freed = refused = news = 0;
            unsure = 0;
            lost = IDX | BITS;
            met = links();
            efClear(gainidx_mon);
            if( (met & IDX) && readIdx() ) sawIdx();

            /* C defect fixed: a bit that could not be read was one that is off. */
            if( (met & BITS) != BITS || !readBits(BITS) ) state idle;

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
            due = BITS;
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
            if( (met & BITS) != BITS || !readBits(BITS) ) state idle;
            told();
            curgain = -1;
            if( owed >= 0 && (~took & ~busy & BITS) )
            {
                due |= BITS & ~(took | busy);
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
            off = took & ~hold(owed) & links();
            if( owed >= 0 && off ) readBits(off);

            /* C shifted the bit PVs unchecked, see init */
            b0 = t0; b1 = t1; b2 = t2; bx = tx;
            if( b0 < 0 || b1 < 0 || b2 < 0 || bx < 0 || b0 > 15 || b1 > 7 || b2 > 3 || bx > 1 )
            {
                newidx = MAX_GAIN;
            }
            else
            {
                newidx = (bx << 3) | (b2 << 2) | (b1 << 1) | b0;
                /* An event from before a put that was lost has written over
                   what was put: the request stands for a bit that is away. */
                off = ~took & ~links() & BITS;
                if( owed >= 0 ) newidx = (newidx & ~off) | (owed & off);
            }
            sprintf(msg,"gainidx = %d",newidx);
            DEBUG_PRINT(2,msg);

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
            refused = 0;
            turn = 0;
        } state putBits

    }

    /* The index is tx t2 t1 t0: 0 to 6 at high speed, 8 to 14 at low noise,
       with the gain of powers[].  One bit is put after the other has answered,
       or has not within 10 s. */
    state putBits
    {
        when( ANY_EVENT && !waits() )
        {
            turn = putNext();
            if( turn ) state putBits;

            freed = 0;
            /* C defect fixed: bits that were not taken were shown as if. */
            if( took != BITS ) met &= ~BITS;
            else unsure = 0;
            if( refused ) state idle;

            curgain = req;
            PVPUT(gain,pow(10,powers[req]));

            /* C defect: clearing the monitors here dropped a request made, or a
               bit changed from outside, while the bits were written.  idle
               clears each one as it takes it. */

        } state idle

        when( delay(10.) )
        {
            turn = 0;
        } state putBits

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
            told();
            if( req >= MIN_GAIN && req < MAX_GAIN && req != UNUSED_GAIN &&
                ( owed >= 0 || req != curgain ) )
            {
                /* A put still out that asks the same, and what a bit took of
                   the same request, count for this one if the bit shows it. */
                sent = (busy | (req == owed ? sent : 0)) & ~(put ^ req);
                due = BITS & ~(sent & (took | busy) & hold(req));
                took &= ~due;
                owed = req;
                curgain = -1;
                freed = 0;
            }
            DEBUG_PRINT(2,"gain change");
        } state changeGain

        when( isFreed() )
        {
            req = owed;
            curgain = -1;
            showIdx(req);
        } state changeGain

        when( unmet() ) {} state meet

        /* told() has taken the flags; named here, they wake the program. */
        when( news || efTest(t0_mon) || efTest(t1_mon) || efTest(t2_mon) ||
              efTest(tx_mon) )
        {
            news = 0;
            DEBUG_PRINT(2,"bits changed, updating");
        } state updateGain

        when( delay(.1) ) {} state idle
    }

}
