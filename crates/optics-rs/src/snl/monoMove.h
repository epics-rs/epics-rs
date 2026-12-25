/*
 * monoMove.h -- how kohzuCtl, kohzuCtl_soft, ml_monoCtl and hrCtl make and
 * watch a move
 *
 * A move is over when every motor it was sent to rests, as its DMOV reads
 * behind the put on the same circuit. C defect: kohzuCtl, kohzuCtl_soft and
 * ml_monoCtl looked at the monitored *Dmov alone, which still reads 1 until a
 * motor in another IOC has answered.
 *
 * A move is sent when every motor of it may go. C defect: a limit was looked at
 * when the energy was typed, if at all, and Put drove the other motors.
 *
 * A move that a motor refuses or never gets is reported so, and the others are
 * stopped. C defect: the status of the puts went unread, and such a move was
 * reported done like any other.
 *
 * A limit switch met on the way stops all motors, once. C defect: a closed
 * switch did so whenever it was looked at, so that kohzuCtl, kohzuCtl_soft and
 * hrCtl stopped motors at rest once a second for good, and none of the four
 * let a motor leave its switch. A stop that was lost with the line is sent
 * again when the motor is back and still moves.
 *
 * A request shown is a request carried out: E, lambda or theta reading other
 * than the program left it is one, whenever it was typed. C defect: the flags
 * of what was typed in a move, or within 0.1 s of another change, were cleared
 * as the program's own echoes.
 *
 * What was typed is not put back. C defect: E and lambda, computed again from
 * the angle, were, over an energy typed within a ms or so of the first, and a
 * readback was, over one that waited.
 *
 * Put is taken by the drive, for all that was typed before it. C defect: a pass
 * for an older value drove that value, and cleared Put, with a newer one typed.
 *
 * A stop is never followed by a move of its own: a request, a tweak or a Put
 * that waited for a move which ended elsewhere is not sent until somebody asks
 * again.
 *
 * Moving stays 1 as long as a move or a typed setpoint is open, and no longer.
 * C defect: the program's own puts, of E's limits for a new lattice, set it
 * until the next move, and a new soft limit cleared it with a setpoint open.
 *
 * What is shown is what Put drives: a setpoint that a new limit draws in is
 * computed again, and no motor moves by it.
 *
 * A program defines
 *	DONE	no move and no typed setpoint is open
 *	STARTED	theta is its motor's, and the limits it is held to are read
 *	REQUESTS	ASK of every setpoint, the one that wins last
 *	TWEAKED	tweaks that were pressed and still wait
 *	TYPED_AFTER(PASS)	the first kind behind PASS that is typed, or PUT_NOW
 *	MOTORS_DONE	AT_REST of every motor
 *	MOTORS_LOST	LOST of any motor
 *	STOPS_LOST	STOP_LOST of every motor
 *	LS_CLOSED	LS_BITS of all motors
 *	LS_AHEAD	LS_BITS of the switches its targets lead towards
 *	READ_MOTORS	READ_MOTOR of every motor
 *	BACK_TO(PREV)	PREV as its record takes it, for COMMAND_IGNORED
 */

/* The motors a move was sent to, by their low bit of LS_BITS. */
int	sent;

/* One of them did not take it or may not; the ones after it are not sent. */
int	refused;
#define MOVE_BEGINS	sent = 0; refused = 0; stopping = 0
#define REFUSE(TEXT) \
	refused = 1; \
	sprintf(seqMsg1, TEXT)

/* Equal limits are none, as in the motor record. A target computed of the limit
 * itself is the limit: hrCtl's way through the angle leaves it 3e-11 off. */
#define ROUNDED(TARGET, LIMIT)	(fabs(TARGET - LIMIT) <= 1e-9*(fabs(LIMIT) + 1))
#define WITHIN(TARGET, HI, LO, TEXT) \
	if (ROUNDED(TARGET, HI)) TARGET = HI; \
	if (ROUNDED(TARGET, LO)) TARGET = LO; \
	if (!refused && HI != LO && (TARGET > HI || TARGET < LO)) { \
		REFUSE(TEXT); \
	}

/* WAS is where the motor was sent before, by the monitor MON. PUT puts CMD, and
 * to a motor in motion without completion: its IOC keeps a put with completion
 * waiting behind another client's, and would start the motor after a STOP. */
#define DRIVE(MOTOR, CMD, TARGET, MON, WAS, PUT) \
	if (!refused) { \
		WAS = MON; \
		CMD = TARGET; \
		if (PUT == pvStatOK) { \
			sent = sent | (MOTOR); \
		} else { \
			REFUSE("A motor refused the move"); \
		} \
	}

/* The motors that were told to stop. A stop can be lost with its circuit, and
 * the put is no witness of it: STOP is read behind it, and only an answer
 * changes UNANSWERED. A stop with completion would wait for the move's own. */
int	stopping;
#define UNANSWERED	(-1)
#define STOP_MOTOR(MOTOR, STOP) \
	stopping = stopping | (MOTOR); \
	STOP = 1; \
	if (pvPut(STOP) == pvStatOK) { \
		pvGetCancel(STOP); \
		STOP = UNANSWERED; \
		pvGet(STOP, ASYNC); \
	} else { \
		STOP = UNANSWERED; \
	}
#define RECALL(MOTOR, STOP) \
	if (sent & (MOTOR)) { \
		STOP_MOTOR(MOTOR, STOP); \
	}
#define STOP_LOST(MOTOR, STOP) \
	((stopping & (MOTOR)) && pvConnected(STOP) && pvGetComplete(STOP) && STOP == UNANSWERED)

/* DMOV is read, as its event may still be on the way: a motor that rests by
 * now gets no stop. */
#define STOP_AGAIN(MOTOR, STOP, RESTS) \
	if (STOP_LOST(MOTOR, STOP)) { \
		RESTS = 0; \
		pvGet(RESTS); \
		if (RESTS) { \
			stopping = stopping & ~(MOTOR); \
		} else { \
			STOP_MOTOR(MOTOR, STOP); \
		} \
	}

/* A server's refusal and a soft limit show only in the motor's own setpoint,
 * which is back where it was. One that moved elsewhere was stopped or sent on
 * by somebody; a closed switch in the way is LS_HIT's. */
#define LOST(MOTOR, CMD, TARGET, WAS) \
	((sent & (MOTOR)) && !(LS_CLOSED & LS_AHEAD & 3*(MOTOR)) \
	&& pvGet(CMD) == pvStatOK && CMD == WAS && CMD != TARGET)

#define MOVE_REFUSED \
	pvPut(seqMsg1); \
	opAlert = 1; \
	pvPut(opAlert); \
	autoMode = 0; \
	pvPut(autoMode); \
	sprintf(seqMsg2, "Set to Manual Mode"); \
	pvPut(seqMsg2)

#define SAME(A, B)	(A == B || (A != A && B != B))

/* What an ao shows of X. */
#define CLAMPED(X, LO, HI)	(HI > LO && X > HI ? HI : HI > LO && X < LO ? LO : X)
#define OUTSIDE(X, LO, HI)	(HI > LO && (X > HI || X < LO))

/* The setpoint that was typed and still waits, and its value. Until it is taken
 * its PV belongs to who typed it: GIVE and SHOW, by which alone the programs
 * write E, lambda, theta and hrCtl's world offset, leave that PV as it is. What
 * was typed must have been looked at, by REQUESTS, before one of them changes. */
#define ASKED_E	1
#define ASKED_LAMBDA	2
#define ASKED_THETA	3
#define ASKED_AGAIN	4	/* where it is, by a new lattice */
int	asked;
double	wanted;
#define GIVE(WHAT, VAR, X) \
	VAR = X; \
	if (asked != WHAT) { \
		pvPut(VAR); \
	}

/* A setpoint computed again: one that comes out as it is was typed, and a newer
 * one may stand in the PV by now. */
double	shown;
#define SHOW(WHAT, VAR, X) \
	shown = VAR; \
	VAR = X; \
	if (SAME(VAR, shown) || fabs(VAR - shown) < 1e-12*fabs(shown)) { \
		VAR = shown; \
	} else if (asked != WHAT) { \
		pvPut(VAR); \
	}

/* It waited for a move that was stopped. */
int	held;

/* The PV is read, as an event may be the late echo of an earlier put. A held
 * request that a limit draws in is not a new one. An ECHO is the readback, put
 * back by the PV's own record, and nobody's request: it is taken over as it
 * is AT_RDBK, or else by a pass that sends no motor. */
double	own;
int	echo;
#define ASK(WHAT, VAR, FLAG, LO, HI)	ASK_OF(WHAT, VAR, FLAG, LO, HI, 0, 0)
#define ASK_OF(WHAT, VAR, FLAG, LO, HI, ECHO, AT_RDBK) \
	VAR = CLAMPED(VAR, LO, HI); \
	if (efTestAndClear(FLAG) || !asked) { \
		own = VAR; \
		if (pvGet(VAR) != pvStatOK || SAME(VAR, own)) { \
			if (asked == WHAT) asked = 0; \
		} else { \
			echo = (ECHO); \
			if (echo && (AT_RDBK || (asked && asked != WHAT))) { \
				if (asked == WHAT) asked = 0; \
			} else { \
				if (asked != WHAT || !SAME(VAR, CLAMPED(wanted, LO, HI))) { \
					held = echo; \
				} \
				asked = WHAT; \
				wanted = VAR; \
				VAR = own; \
			} \
		} \
	}

/* Between two passes: a hold ends with the request it was for. Moving is read
 * first, so a request that raised it is seen. */
#define READY_FOR_REQUESTS	pvGet(movingNow); REQUESTS; if (!asked && !(TWEAKED)) held = 0; if (!putVals) putPass = NO_PUT
#define MOVING_ENDS	(movingNow && DONE && !asked && !putVals)
#define TAKE(VAR)	asked = 0; VAR = wanted
#define OPEN(VAR)	TAKE(VAR); DONE = 0
#define ASK_AGAIN	REQUESTS; if (!asked) asked = ASKED_AGAIN

/* What Put means to the drive: the kind of what was typed before it that passes
 * first, in waitForCmnd's order, and PUT_NOW behind them all. Each kind passes
 * once, or a client that goes on typing would keep Put waiting. Before the
 * program has STARTED, Put would drive the theta the IOC came up with. */
#define NO_PUT	0
#define FOR_LATTICE	3
#define FOR_SETPOINT	9
#define E_INC	11
#define E_DEC	12
#define L_INC	13
#define L_DEC	14
#define TH_INC	15
#define TH_DEC	16
#define FOR_OFFSET	30
#define PUT_NOW	99
#define FOR_TWEAK	(putPass >= E_INC && putPass < FOR_OFFSET)
int	putPass;
int	button;	/* the tweak that is served */
#define FIRST(KIND, IS_TYPED, PASS, ELSE)	(PASS < KIND && IS_TYPED ? KIND : ELSE)
#define E_TWEAKS_AFTER(PASS, ELSE) \
	FIRST(E_INC, ETweakInc, PASS, \
	FIRST(E_DEC, ETweakDec, PASS, \
	FIRST(L_INC, LTweakInc, PASS, \
	FIRST(L_DEC, LTweakDec, PASS, ELSE))))
#define LOOK_FOR_PUT \
	if (!putVals || !(STARTED)) { \
		putPass = NO_PUT; \
	} else if (autoMode) { \
		putPass = PUT_NOW; \
	} else { \
		REQUESTS; \
		putPass = TYPED_AFTER(putPass); \
	}

/* Put is for what is shown when the drive begins: what is typed after that
 * waits for a Put of its own. It is cleared behind the motors' puts, for a
 * client that waits for that and then looks at the motors. */
#define TAKE_PUT	putVals = 0; pvPut(putVals); putPass = NO_PUT

/* What a refused setpoint falls back to: what came through the limits last. */
#define KEEP_SETPOINTS \
	prev_theta = theta; \
	prev_E = E; \
	prev_lambda = lambda; \
	prev_thetaMotDesired = thetaMotDesired; \
	prev_yMotDesired = yMotDesired; \
	prev_zMotDesired = zMotDesired
#define COMMAND_IGNORED \
	REQUESTS; \
	GIVE(ASKED_E, E, BACK_TO(prev_E)); \
	GIVE(ASKED_THETA, theta, BACK_TO(prev_theta)); \
	GIVE(ASKED_LAMBDA, lambda, BACK_TO(prev_lambda)); \
	thetaMotDesired = prev_thetaMotDesired; \
	pvPut(thetaMotDesired); \
	yMotDesired = prev_yMotDesired; \
	pvPut(yMotDesired); \
	zMotDesired = prev_zMotDesired; \
	pvPut(zMotDesired); \
	sprintf(seqMsg2, "Command ignored"); \
	pvPut(seqMsg2)

/* The motor did not end where it was sent, and was not left there either. */
#define STRAYED(MOTOR, CMD, TARGET) \
	((sent & (MOTOR)) && pvGet(CMD) == pvStatOK && CMD != TARGET)
#define HOLD_REQUESTS(ANY_STRAYED) \
	REQUESTS; \
	if ((asked || TWEAKED || putVals) && (refused || limitStop != NO_LIMIT || ANY_STRAYED)) { \
		held = (asked || TWEAKED); \
		TAKE_PUT; \
		if (!refused && limitStop == NO_LIMIT) { \
			sprintf(seqMsg1, "Move stopped, new request not done"); \
			pvPut(seqMsg1); \
			sprintf(seqMsg2, "Hit MOVE to do it"); \
			pvPut(seqMsg2); \
			opAlert = 1; \
			pvPut(opAlert); \
		} \
	}

/* DMOV keeps its last value while the motor's IOC is away. */
#define AT_REST(MOTOR, DMOV) \
	(DMOV && (!(sent & (MOTOR)) || pvConnected(DMOV)))

/* A get that fails leaves the variable, and may still return pvStatOK: only
 * an answer sets RESTS. One motor that moves ends the pass: over a slow line a
 * lost stop would wait for the rest of it. */
int	unread;
#define READ_MOTOR(MOTOR, RESTS, RDBK, HLS, LLS) \
	if (!unread) { \
		RESTS = 0; \
		pvGet(RESTS); \
		if (!RESTS && (sent & (MOTOR))) { \
			unread = 1; \
		} else { \
			pvGet(RDBK); pvGet(HLS); pvGet(LLS); \
		} \
	}

/* The two switches of a motor. */
#define LS_BITS(MOTOR, HIGH, LOW) ((MOTOR)*((HIGH) != 0) + 2*(MOTOR)*((LOW) != 0))

/* The motors rest and were read after they stopped: *Dmov may arrive ahead of
 * the readback and of the switch that ended the motion. */
int	atRest;

/* Closed switches that no motor meets now: it rests on them or leaves them. */
int	lsSeen;

/* The switches that ended the last motion, and what became of it. */
int	lsMet;
#define NO_LIMIT	0
#define LIMIT_STOPPING	1	/* the motors were stopped */
#define LIMIT_STOPPED	2	/* they rest, and the message stays */
#define LIMIT_RESTARTED	3	/* one moves again: off the switch, or it settles there */
int	limitStop;

#define LS_HIT(MOTOR)	(limitStop != LIMIT_STOPPING && (LS_CLOSED & ~lsSeen & LS_BITS(MOTOR, 1, 1)))
#define LS_STOP		lsMet = LS_CLOSED & ~lsSeen; limitStop = LIMIT_STOPPING

#define LS_COMMANDED	lsSeen = LS_CLOSED & ~(LS_AHEAD & 3*sent); limitStop = NO_LIMIT; atRest = 0
#define LS_MOVING	lsSeen = lsSeen & LS_CLOSED

#define LS_STARTED	(atRest && !MOTORS_DONE)
#define LS_START	atRest = 0; if (limitStop == LIMIT_STOPPED) limitStop = LIMIT_RESTARTED
#define LS_ENDED	(!atRest && MOTORS_DONE && (!unread || delay(.1)))
#define LS_END		unread = 0; READ_MOTORS; atRest = !unread && MOTORS_DONE
#define LS_REST		stopping = 0; \
			lsSeen = LS_CLOSED; \
			if (limitStop == LIMIT_RESTARTED && !(lsMet & lsSeen)) limitStop = NO_LIMIT; \
			if (limitStop != NO_LIMIT) limitStop = LIMIT_STOPPED
