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
 * Of E, lambda and theta the one typed last is the request, and the others then
 * show what it gives.
 *
 * What was typed is not put back. C defect: E and lambda, computed again from
 * the angle, were, over an energy typed within a ms or so of the first, and a
 * readback was, over one that waited.
 *
 * Put is taken by the drive, for all that was typed before it. C defect: a pass
 * for an older value drove that value, and cleared Put, with a newer one typed.
 * Pressed again while the drive sends the motors, it is one press with the first,
 * and what was typed between the two is only shown.
 *
 * A stop is never followed by a move of its own: a request, a tweak or a Put
 * that waited when STOP was pressed on a motor, or for a move which ended
 * elsewhere, is not sent until somebody asks again.
 *
 * STOP ends the motion of its motor also when it was pressed while the setpoint
 * was on the way there. C defect: the motor, still at rest, had nothing to end,
 * and then went.
 *
 * Moving stays 1 as long as a move or a typed setpoint is open, and no longer.
 * C defect: the program's own puts, of E's limits for a new lattice, set it
 * until the next move, and a new soft limit cleared it with a setpoint open.
 *
 * A cut of the line to the program's own records changes nothing: what it put
 * meanwhile is put again, and what was asked meanwhile is shown, but waits for a
 * Put. C defect: a Put or a tweak whose 0 was lost was carried out twice, a lost
 * 0 of Moving left it at 1, and the values told anew counted as typed, which set
 * Manual.
 *
 * What is shown is what Put drives: a setpoint that a new limit draws in is
 * computed again, and no motor moves by it.
 *
 * A program defines
 *	DONE	no move and no typed setpoint is open
 *	STARTED	theta is its motor's, and the limits it is held to are read
 *	SETPOINTS	ASK of every setpoint, then YIELD of it, or THE_LAST_COUNTS
 *	SETPOINTS_TOLD	an event of any setpoint is there
 *	TWEAKED	tweaks that were pressed and still wait
 *	SHOWN(EACH)	what it puts for the operator to read, limits first
 *	ASKED_FOR(EACH)	what it puts and the operator too: the setpoints, Moving
 *	BUTTONS(EACH)	Put and the tweaks, each with its number
 *	TYPED_AFTER(PASS)	the first kind behind PASS that is typed, or PUT_NOW
 *	MOTORS_DONE	AT_REST of every motor
 *	MOTORS_LOST	LOST of every motor
 *	STOPS_LOST	STOP_LOST of every motor
 *	STOPS_TOLD	an event of any motor's STOP is there
 *	HEAR_STOPS	HEAR_STOP of every motor
 *	LS_CLOSED	LS_BITS of all motors
 *	LS_AHEAD	LS_BITS of the switches its targets lead towards
 *	READ_MOTORS	READ_MOTOR of every motor
 *	SPEEDS_BACK	SPEED_BACK of every motor
 *	TAKEN(WHAT, X)	X as the record of that setpoint takes it
 *	BACK_TO(WHAT, PREV)	PREV so that its record goes back to it
 */

/* The motors a move was sent to, by their low bit of LS_BITS. */
int	sent;

/* One of them did not take it or may not; the ones after it are not sent. */
int	refused;
#define MOVE_BEGINS	sent = 0; refused = 0; stopping = 0; atRest = 0; PASS_ENDS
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

/* WAS is where the motor was sent before, by the monitor MON, and RESTED when it
 * was read at rest behind that, before PUT reads RESTS again. PUT puts CMD, and
 * to a motor in motion without completion: its IOC keeps a put with completion
 * waiting behind another client's, and would start the motor after a STOP. */
#define DRIVE(MOTOR, CMD, TARGET, MON, WAS, RESTS, RESTED, PUT) \
	if (!refused) { \
		WAS = MON; \
		RESTED = STAMP(RESTS); \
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
		pressed = pressed | (MOTOR); \
		if (!(stopping & (MOTOR))) { \
			STOP_MOTOR(MOTOR, STOP); \
		} \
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
 * by somebody, and one that was stopped before it got off stands there too; a
 * closed switch in the way is LS_HIT's. */
#define LOST(MOTOR, CMD, TARGET, WAS) \
	((sent & ~pressed & (MOTOR)) && !(LS_CLOSED & LS_AHEAD & 3*(MOTOR)) \
	&& pvGet(CMD) == pvStatOK && CMD == WAS && CMD != TARGET ? (MOTOR) : 0)

/* The motors at a speed of the move, CMD, to which the one of before, OLD, is
 * owed. No put is a witness of it, so VELO is read behind it: one that shows
 * neither got its speed from somebody else, or cannot go back to OLD. */
int	sped;
double	given;
#define UNREAD	(-1)
#define READ_SPEED(MOTOR, OLD) \
	if (!(sped & (MOTOR))) { \
		OLD = UNREAD; \
		pvGet(OLD); \
	}
#define SPEED(MOTOR, CMD, NEW) \
	CMD = NEW; \
	pvPut(CMD); \
	sped = sped | (MOTOR)
#define SPEED_BACK(MOTOR, CMD, OLD) \
	if (sped & (MOTOR)) { \
		given = CMD; \
		CMD = OLD; \
		pvPut(CMD); \
		CMD = UNREAD; \
		pvGet(CMD); \
		if (CMD == OLD || (CMD != UNREAD && CMD != given)) { \
			sped = sped & ~(MOTOR); \
		} \
		CMD = given; \
	}

#define MOVE_REFUSED \
	pvPut(seqMsg1); \
	opAlert = 1; \
	pvPut(opAlert); \
	TO_MANUAL; \
	sprintf(seqMsg2, "Set to Manual Mode"); \
	pvPut(seqMsg2)

#define SAME(A, B)	(A == B || (A != A && B != B))

/* What an ao shows of X. */
#define CLAMPED(X, LO, HI)	(HI > LO && X > HI ? HI : HI > LO && X < LO ? LO : X)
#define OUTSIDE(X, LO, HI)	(HI > LO && (X > HI || X < LO))

/* When a setpoint was typed, by its kind and as its PV tells, or 0, and what.
 * It waits until a pass takes it, and until then its PV belongs to who typed
 * it: GIVE and SHOW, by which alone the programs write E, lambda, theta and
 * hrCtl's world offset, leave that PV as it is. What was typed must have been
 * looked at, by REQUESTS, before one of them changes. The kind that a pass
 * serves keeps its time until PASS_ENDS, as an older one may be seen after it. */
#define ASKED_E	1
#define ASKED_LAMBDA	2
#define ASKED_THETA	3
#define ASKED_AGAIN	4	/* where it is, by a new lattice */
#define KINDS	7	/* hrCtl has two more */
double	typedAt[KINDS];
double	typed[KINDS];
int	serving;
int	asked;	/* the kind that is taken next */
int	kind;
#define WAITS(WHAT)	(typedAt[WHAT] != 0 && serving != WHAT)
#define DROP(WHAT)	if (WAITS(WHAT)) typedAt[WHAT] = 0
#define PASS_ENDS	typedAt[serving] = 0; serving = 0
#define AN_ECHO	1	/* older than all that is typed */
%%static double monoMove_seconds(epicsTimeStamp at) { return at.secPastEpoch + 1e-9*at.nsec; }
#define STAMP(VAR)	monoMove_seconds(pvTimeStamp(VAR))
#define ARRIVED(VAR)	(2 + STAMP(VAR))

/* Where a request stands to a press of STOP that is told now. Its PV may be read
 * before its event is told. The events come in the order of the puts, so one that
 * is not told as a press is was typed behind it. A look that hears no press ends
 * that: the event may never come, as a record need not tell every value. */
#define BEHIND	1	/* a press, or first seen now, and not told yet */
#define OVERDUE	2	/* seen at the look before, which heard no press; not told yet */
#define LATE	4	/* was BEHIND, and told since the look */
#define NEW	8	/* told now, or since the look before: on either side */
#define WAITED	16	/* at the look before */
#define HELD	32	/* when the motors were stopped, so its pass only shows it */
int	stands[KINDS];	/* [0] is a tweak */
int	standing;	/* one or more of those that wait stand so */
#define IS_HELD	(stands[serving] == HELD || (!serving && (standing & HELD)))

/* What the events told last, and when it was typed: a motor record tells a value
 * again, with a new time, when it turns towards it, and a limit that draws one
 * in makes no new request of it. */
double	told[KINDS];
double	toldAt[KINDS];
int	news;	/* another value than the last was told at this look */
#define IS_TOLD(WHAT, X, LO, HI) \
	(toldAt[WHAT] != 0 && (SAME(X, told[WHAT]) || SAME(X, CLAMPED(told[WHAT], LO, HI))))
#define HEAR(WHAT, SEEN, LO, HI) \
	while (pvGetQ(SEEN)) { \
		fresh = 1; \
		if (!IS_TOLD(WHAT, SEEN, LO, HI)) { \
			toldAt[WHAT] = ARRIVED(SEEN); \
			news = 1; \
		} \
		told[WHAT] = SEEN; \
		if (IS_TOLD(WHAT, typed[WHAT], LO, HI)) { \
			if (stands[WHAT] == BEHIND) stands[WHAT] = LATE; \
			if (stands[WHAT] == OVERDUE) stands[WHAT] = WAITED; \
		} \
	}

#define GIVE(WHAT, VAR, X) \
	VAR = TAKEN(WHAT, X); \
	if (!WAITS(WHAT)) { \
		pvPut(VAR); \
	}

/* A setpoint computed again: one that comes out as it is was typed, and a newer
 * one may stand in the PV by now. */
double	shown;
#define SHOW(WHAT, VAR, X) \
	shown = VAR; \
	VAR = TAKEN(WHAT, X); \
	if (SAME(VAR, shown) || fabs(VAR - shown) < 1e-12*fabs(shown)) { \
		VAR = shown; \
	} else if (!WAITS(WHAT)) { \
		pvPut(VAR); \
	}

/* The PV is read, as an event may be the late echo of an earlier put, and of a
 * PV that does not answer its last event counts; the
 * events of its monitored twin SEEN tell when it was typed, as a record that
 * is processed later has a new time. A request that a limit draws in is not a
 * new one: it stands as it did, and is as old as it was. An ECHO is a
 * readback, put back by the PV's own record, and nobody's request. A PV that
 * reads as it was last told, before our own put, did not get that put. */
#define OF_THE_TARGET	1	/* taken over as it is */
#define OF_A_REST	2	/* somewhere else: by a pass that sends no motor */
#define OF_THE_WAY	3	/* the PV goes back to what was typed there, or driven */
double	own;
int	echo;
int	fresh;
int	putAgain;
/* The line to our own records was cut, and all is not put again yet. */
#define CUT	(putAgain || efTest(lineCut))
int	silent;	/* one of them did not answer */
int	lineLost;	/* what was asked in the cut waits, and is not told of yet */
#define ASK(WHAT, VAR, SEEN, FLAG, LO, HI)	ASK_OF(WHAT, VAR, SEEN, FLAG, LO, HI, 0)
#define ASK_OF(WHAT, VAR, SEEN, FLAG, LO, HI, ECHO) \
	VAR = CLAMPED(VAR, LO, HI); \
	fresh = efTestAndClear(FLAG); \
	news = 0; \
	HEAR(WHAT, SEEN, LO, HI); \
	if (fresh || CUT || !WAITS(WHAT)) { \
		own = VAR; \
		if (WAITS(WHAT)) VAR = CLAMPED(typed[WHAT], LO, HI); \
		if (fresh && toldAt[WHAT] != 0) VAR = CLAMPED(told[WHAT], LO, HI); \
		if (pvGet(VAR) != pvStatOK) silent = 1; \
		if (WAITS(WHAT) && !fresh && SAME(VAR, CLAMPED(typed[WHAT], LO, HI))) { \
			VAR = own; \
		} else if (SAME(VAR, own)) { \
			DROP(WHAT); \
		} else if (!news && !WAITS(WHAT) && IS_TOLD(WHAT, VAR, LO, HI)) { \
			VAR = own; \
			if (putAgain) pvPut(VAR); \
		} else { \
			echo = (ECHO); \
			kind = KINDS - 1; \
			while (kind && (kind == WHAT || typedAt[kind] == 0)) kind--; \
			if (echo == OF_THE_WAY) { \
				VAR = own; \
				if (WAITS(WHAT)) VAR = typed[WHAT]; \
				VAR = TAKEN(WHAT, BACK_TO(WHAT, VAR)); \
				pvPut(VAR); \
				if (WAITS(WHAT)) { \
					typed[WHAT] = VAR; \
					VAR = own; \
				} \
			} else if (echo && (echo == OF_THE_TARGET || kind)) { \
				DROP(WHAT); \
			} else { \
				if (!WAITS(WHAT) || !SAME(VAR, CLAMPED(typed[WHAT], LO, HI))) { \
					if (serving == WHAT && stands[WHAT] == HELD) stands[0] = HELD; \
					if (CUT && !echo) lineLost = 1; \
					stands[WHAT] = (echo || CUT ? HELD : fresh && IS_TOLD(WHAT, VAR, LO, HI) ? NEW : BEHIND); \
				} \
				typedAt[WHAT] = (echo ? AN_ECHO : fresh && IS_TOLD(WHAT, VAR, LO, HI) ? toldAt[WHAT] : ARRIVED(VAR)); \
				typed[WHAT] = VAR; \
				VAR = own; \
				if (serving == WHAT) serving = 0; \
			} \
		} \
	}

/* One that is older than a kind which decides all it decides is no request any
 * more. Its PV goes back to what the program has, for the pass to compute it. */
#define BEATS(NEWER, WHAT)	(typedAt[NEWER] > typedAt[WHAT])
#define YIELD(WHAT, VAR, IS_BEATEN) \
	if (WAITS(WHAT) && (IS_BEATEN)) { \
		if (typedAt[WHAT] == AN_ECHO) { \
			VAR = typed[WHAT]; \
		} else { \
			VAR = TAKEN(WHAT, BACK_TO(WHAT, VAR)); \
			pvPut(VAR); \
		} \
		typedAt[WHAT] = 0; \
	}
#define THE_LAST_COUNTS \
	YIELD(ASKED_THETA, theta, BEATS(ASKED_LAMBDA, ASKED_THETA) || BEATS(ASKED_E, ASKED_THETA)); \
	YIELD(ASKED_LAMBDA, lambda, BEATS(ASKED_THETA, ASKED_LAMBDA) || BEATS(ASKED_E, ASKED_LAMBDA)); \
	YIELD(ASKED_E, E, BEATS(ASKED_THETA, ASKED_E) || BEATS(ASKED_LAMBDA, ASKED_E))

/* Those that remain are taken in the order they were typed. */
#define FIND_NEXT \
	if (asked != ASKED_AGAIN) asked = 0; \
	standing = 0; \
	for (kind = KINDS - 1; kind; kind--) { \
		if (WAITS(kind)) { \
			standing = standing | stands[kind]; \
			if (typedAt[asked] == 0 || BEATS(asked, kind)) asked = kind; \
		} \
	}
int	looks;	/* the start is over, which writes the setpoints itself */
#define REQUESTS	if (looks) { SETPOINTS; FIND_NEXT; }

/* A button or a mode stands until the program has answered it with 0: one told
 * anew with the time of the press that was answered had its answer lost. */
#define PUT_BUTTON	0
#define ACK_BUTTON	1
#define AUTO_BUTTON	2
double	answered[32];	/* the tweaks by their numbers below */
#define STANDS(N, VAR)	(VAR && ARRIVED(VAR) != answered[N])
#define PRESSED(N, VAR)	(!CUT && STANDS(N, VAR))
#define ANSWER(N, VAR)	answered[N] = ARRIVED(VAR); VAR = 0; pvPut(VAR)
#define PUT_PRESSED	PRESSED(PUT_BUTTON, putVals)
#define IN_AUTO	STANDS(AUTO_BUTTON, autoMode)
#define TO_MANUAL	ANSWER(AUTO_BUTTON, autoMode)

/* An event that brings the value which was used already is no change. */
#define CHANGED(FLAG, VAR, USED)	(efTest(FLAG) && !SAME(VAR, USED))
#define USE(FLAG, VAR, USED)	efClear(FLAG); USED = VAR

/* Between two moves. */
#define BY_TYPING	1
#define BY_TWEAK	2
#define BY_PUT	4
#define WAITING \
	(BY_TYPING*((standing & (NEW | WAITED | HELD)) != 0) + BY_TWEAK*(TWEAKED != 0) \
	+ BY_PUT*(PUT_PRESSED != 0))
int	waits;	/* at this look */
int	waited;	/* at the look before, and since then */
#define LOOK \
	LISTEN; \
	if (pressed && (waited & waits)) { \
		HOLD(waited & waits, NEW | WAITED | HELD); \
		TELL_STOPPED; \
	} \
	HEARD; \
	if (!(TWEAKED)) stands[0] = NEW
#define UNSEEN	(looks && ((WAITING & ~waited) || SETPOINTS_TOLD))
/* STOP pressed in the start holds what waited as it was heard. What was typed
 * cannot be told from the start's own puts there, so all of it is held, or
 * nothing when Put came behind the press. */
#define IN_THE_START	(BY_TYPING | WAITING)
int	stopped;	/* what such a press holds */
/* Moving is read first, so a request that raised it is seen. */
#define READY_FOR_REQUESTS \
	if (!looks) { \
		HEAR_STOPS; \
		pressed = (stopped != 0); \
		waited = BY_TYPING | BY_TWEAK | BY_PUT; \
		if (stopped) { \
			waited = (PUT_PRESSED && !(stopped & BY_PUT) ? 0 : stopped); \
		} \
		looks = 1; \
		REQUESTS; \
		for (kind = KINDS - 1; kind; kind--) { \
			if (stands[kind] == BEHIND) stands[kind] = NEW; \
		} \
	} \
	movingNow = MOVING; \
	pvGet(movingNow); \
	LOOK; \
	PASS_ENDS; \
	if (!PUT_PRESSED) putPass = NO_PUT
/* Not in a cut: the answer to a Put raises Moving in the database, and when that
 * ends on its own the soft E falls back to its readback. */
#define MOVING_ENDS	(movingNow && DONE && !asked && !PUT_PRESSED && !CUT)
#define TAKE(VAR)	PASS_ENDS; serving = asked; VAR = typed[serving]; FIND_NEXT
#define OPEN(VAR)	TAKE(VAR); DONE = 0
#define ASK_AGAIN	REQUESTS; if (!asked) asked = ASKED_AGAIN

/* What Put means to the drive: the kind of what was typed before it that passes
 * first, in waitForCmnd's order, and PUT_NOW behind them all. Each kind passes
 * once, or a client that goes on typing would keep Put waiting. Before the
 * program has STARTED, Put would drive the theta the IOC came up with, and
 * before it looks what was typed is not seen. */
#define NO_PUT	0
#define FOR_LATTICE	3
#define FOR_SETPOINT	9
#define E_INC	13
#define E_DEC	14
#define L_INC	15
#define L_DEC	16
#define TH_INC	17
#define TH_DEC	18
#define FOR_OFFSET	30
#define PUT_NOW	99
#define FOR_TWEAK	(putPass >= E_INC && putPass < FOR_OFFSET)
int	putPass;
int	button;	/* the tweak that is served */
#define FIRST(KIND, IS_TYPED, PASS, ELSE)	(PASS < KIND && IS_TYPED ? KIND : ELSE)
#define E_TWEAKS_AFTER(PASS, ELSE) \
	FIRST(E_INC, PRESSED(E_INC, ETweakInc), PASS, \
	FIRST(E_DEC, PRESSED(E_DEC, ETweakDec), PASS, \
	FIRST(L_INC, PRESSED(L_INC, LTweakInc), PASS, \
	FIRST(L_DEC, PRESSED(L_DEC, LTweakDec), PASS, ELSE))))
#define LOOK_FOR_PUT \
	if (!PUT_PRESSED || !looks || !(STARTED)) { \
		putPass = NO_PUT; \
	} else if (IN_AUTO) { \
		putPass = PUT_NOW; \
	} else { \
		REQUESTS; \
		putPass = TYPED_AFTER(putPass); \
	}

/* Put is for what is shown when the drive begins: what is typed after that
 * waits for a Put of its own. It is cleared behind the motors' puts, for a
 * client that waits for that and then looks at the motors. */
#define TAKE_PUT \
	pvGetCancel(putCleared); \
	pvGet(putCleared, ASYNC); \
	ANSWER(PUT_BUTTON, putVals); \
	putPass = NO_PUT

/* A press ahead of that clear is no event, 1 over 1, and is one with the press
 * before it. The get tells when the last one came: what was typed before it is
 * shown, and does not hold Moving for a Put that nobody will press again. */
#define TAKEN_WITH_PUT \
	if (putCleared && typedAt[serving] && typedAt[serving] <= ARRIVED(putCleared)) DONE = 1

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
	GIVE(ASKED_E, E, BACK_TO(ASKED_E, prev_E)); \
	GIVE(ASKED_THETA, theta, BACK_TO(ASKED_THETA, prev_theta)); \
	GIVE(ASKED_LAMBDA, lambda, BACK_TO(ASKED_LAMBDA, prev_lambda)); \
	thetaMotDesired = prev_thetaMotDesired; \
	pvPut(thetaMotDesired); \
	yMotDesired = prev_yMotDesired; \
	pvPut(yMotDesired); \
	zMotDesired = prev_zMotDesired; \
	pvPut(zMotDesired); \
	sprintf(seqMsg2, "Command ignored"); \
	pvPut(seqMsg2)

/* What waited is not done any more, so Moving ends: its pass only shows it. Of
 * the setpoints that is so for those that stand as in WHICH. */
#define HOLD(WHAT, WHICH) \
	for (kind = KINDS - 1; kind; kind--) { \
		if (((WHAT) & BY_TYPING) && WAITS(kind) && (stands[kind] & (WHICH))) { \
			stands[kind] = HELD; \
			standing = standing | HELD; \
		} \
	} \
	if ((WHAT) & BY_TWEAK) stands[0] = HELD; \
	DONE = 1; \
	if ((WHAT) & BY_PUT) { \
		TAKE_PUT; \
	}
#define TELL_NOT_DONE(WHY) \
	sprintf(seqMsg1, WHY); \
	pvPut(seqMsg1); \
	sprintf(seqMsg2, "Hit MOVE to do it"); \
	pvPut(seqMsg2); \
	opAlert = 1; \
	pvPut(opAlert)
#define TELL_STOPPED	TELL_NOT_DONE("Move stopped, new request not done")

/* Between two moves too, behind a cut. The limits are put first, as they draw a
 * setpoint in. A second cut meanwhile sets the flag anew. */
#define HERE(VAR)	&& pvConnected(VAR)
#define BUTTON_HERE(N, VAR)	HERE(VAR)
#define OURS_HERE \
	(pvConnected(autoMode) && pvConnected(opAck) && pvConnected(opAlert) \
	&& pvConnected(seqMsg1) && pvConnected(seqMsg2) \
	SHOWN(HERE) ASKED_FOR(HERE) BUTTONS(BUTTON_HERE))
#define PUT_BACK(VAR)	pvPut(VAR);
#define BUTTON_BACK(N, VAR) \
	if (!silent) { \
		if (pvGet(VAR) != pvStatOK) { \
			silent = 1; \
		} else if (VAR) { \
			if (STANDS(N, VAR)) lineLost = 1; \
			ANSWER(N, VAR); \
		} \
	}
#define LINE_BACK \
	putAgain = 1; \
	efClear(lineCut); \
	SHOWN(PUT_BACK) \
	pvPut(seqMsg1); \
	pvPut(seqMsg2); \
	pvPut(opAlert); \
	silent = 0; \
	REQUESTS; \
	BUTTONS(BUTTON_BACK) \
	if (!silent && pvGet(autoMode) != pvStatOK) silent = 1; \
	if (!silent && autoMode && !IN_AUTO) { \
		TO_MANUAL; \
	} \
	putAgain = 0; \
	if (silent || !OURS_HERE) efSet(lineCut); \
	if (lineLost && !CUT) { \
		lineLost = 0; \
		TELL_NOT_DONE("Line was lost, request not done"); \
	}

/* The motors on which STOP was pressed and is not judged yet. One that settles
 * where it was sent, or rests, tells of it in no other way. The monitored twin
 * of its STOP is TOLD every press, also one that comes while the program is
 * busy, and the program's own; a press holds what waited at the look before it,
 * and what is typed after it is done. What waits is read before the presses, so
 * that one is told which is older than an event that was read. */
int	pressed;

/* The motor's IOC says whether a press came before the setpoint of the move: it
 * tells of STOP with the time at which the record was processed last, and of the
 * setpoint with that of its own processing. A MON that is neither the setpoint
 * nor older than the press is where a motor was stopped, by this press in this
 * move or before it in somebody else's; CMD, read behind the put, tells which.
 * MON says nothing if the motor WAS sent there before, and may have left it: a
 * STOP too many ends before the next setpoint, which goes behind it. As an event
 * can fall between the reads of MON and of its time, SEE takes both from one. */
double	seen;
double	seenAt;
#define SEE(MON) \
	seenAt = -1; \
	while (seenAt != STAMP(MON)) { \
		seenAt = STAMP(MON); \
		seen = MON; \
	}
#define AHEAD(TOLD, CMD, TARGET, WAS) \
	(WAS == TARGET || (seen == TARGET) == (STAMP(TOLD) < seenAt) \
	|| (seen != TARGET && (pvGet(CMD) != pvStatOK || CMD == TARGET)))

/* The first press of a move that is told ends the motion of its motor, if need
 * be by a STOP of the program's own, which goes behind the setpoint on the same
 * circuit. One from before RESTED, told late, was for the move before. */
int	sentAgain;
#define HEAR_STOP(MOTOR, TOLD, STOP, CMD, MON, TARGET, WAS, RESTED) \
	while (pvGetQ(TOLD)) { \
		if (TOLD && (!(sent & (MOTOR)) || STAMP(TOLD) >= RESTED)) { \
			SEE(MON); \
			if ((sent & ~pressed & ~stopping & (MOTOR)) && !atRest && AHEAD(TOLD, CMD, TARGET, WAS)) { \
				STOP_MOTOR(MOTOR, STOP); \
				sentAgain = 1; \
			} \
			pressed = pressed | (MOTOR); \
			if (!looks) stopped = stopped | IN_THE_START; \
		} \
	}
#define LISTEN \
	REQUESTS; \
	waits = (looks ? WAITING : 0); \
	HEAR_STOPS
#define HEARD \
	for (kind = KINDS - 1; kind; kind--) { \
		if (stands[kind] == BEHIND || (stands[kind] == OVERDUE && pressed)) { \
			stands[kind] = (pressed ? BEHIND : OVERDUE); \
		} else if (stands[kind] != HELD) { \
			stands[kind] = WAITED; \
		} \
	} \
	FIND_NEXT; \
	pressed = 0; \
	waited = ((waits | BY_TYPING) & WAITING)

/* A press that is not heard yet may be why. It is told before the setpoint that
 * went back by it, so each is read once, and then its press is heard. */
int	lost;
#define LOOK_FOR_LOST(THE_LOST) \
	if (!refused) { \
		lost = THE_LOST; \
		if (lost) { \
			HEAR_STOPS; \
		} \
		if (lost & ~pressed) { \
			REFUSE("A motor refused the move"); \
		} \
	}

/* On the way to the motors: the drive is held, and what was typed behind it,
 * but for a request that is not told as the press is. */
#define LOOK_FOR_STOP \
	HEAR_STOPS; \
	if (pressed) { \
		REQUESTS; \
		if (STANDS(PUT_BUTTON, putVals) || (IN_AUTO && (WAITING || (standing & LATE) \
		|| !(stands[serving] & (BEHIND | OVERDUE | HELD))))) { \
			if (!(stands[serving] & (BEHIND | OVERDUE))) stands[serving] = HELD; \
			HOLD(WAITING | BY_TYPING | BY_PUT, LATE | NEW | WAITED | HELD); \
			TELL_STOPPED; \
		} \
		pressed = 0; \
	} \
	waited = (waited & WAITING)

/* On the way of the motors. A press that reached its motor there is told of at
 * the end, if something waits. */
#define PRESSED_ON_THE_WAY	(sent && !atRest && STOPS_TOLD)
#define HEAR_ON_THE_WAY \
	sentAgain = 0; \
	HEAR_STOPS; \
	if (sentAgain) { \
		TELL_STOPPED; \
	}

/* The motor did not end where it was sent, and was not left there either: its
 * SPMG or another client, or a STOP whose event was lost with the line. */
#define STRAYED(MOTOR, CMD, TARGET) \
	((sent & (MOTOR)) && pvGet(CMD) == pvStatOK && CMD != TARGET)
#define ALL_THAT_WAIT	(BEHIND | OVERDUE | LATE | NEW | WAITED | HELD)
#define HOLD_REQUESTS(ANY_STRAYED) \
	LISTEN; \
	if ((waits || asked) && (refused || limitStop != NO_LIMIT || pressed || ANY_STRAYED)) { \
		HOLD(waits | BY_TYPING, ALL_THAT_WAIT); \
		if (!refused && limitStop == NO_LIMIT) { \
			TELL_STOPPED; \
		} \
	} \
	HEARD

/* Behind a motion that is not the program's, which ends in Manual. */
#define HOLD_PUT \
	LISTEN; \
	if (pressed && (waits & BY_PUT)) { \
		HOLD(waits | BY_TYPING, ALL_THAT_WAIT); \
		TELL_STOPPED; \
	} \
	HEARD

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

#define LS_COMMANDED	lsSeen = LS_CLOSED & ~(LS_AHEAD & 3*sent); limitStop = NO_LIMIT
#define LS_MOVING	lsSeen = lsSeen & LS_CLOSED

#define LS_STARTED	(atRest && !MOTORS_DONE)
#define LS_START	atRest = 0; if (limitStop == LIMIT_STOPPED) limitStop = LIMIT_RESTARTED
#define LS_ENDED	(!atRest && MOTORS_DONE && (!unread || delay(.1)))
#define LS_END		unread = 0; READ_MOTORS; atRest = !unread && MOTORS_DONE
#define LS_REST		stopping = 0; \
			lsSeen = LS_CLOSED; \
			if (limitStop == LIMIT_RESTARTED && !(lsMet & lsSeen)) limitStop = NO_LIMIT; \
			if (limitStop != NO_LIMIT) limitStop = LIMIT_STOPPED

/* The Set flag of ours, in updateSet. Told again as it was before our own put it
 * did not get that put, and is no new setting. */
#define SET_TOLD(FLAG, CMD, LAST, AT) \
	CMD = FLAG; \
	if (pvGet(CMD) == pvStatOK && CMD != LAST && ARRIVED(CMD) == AT) { \
		CMD = LAST; \
		pvPut(CMD); \
	} else if (CMD == FLAG) { \
		LAST = FLAG; \
		AT = ARRIVED(CMD); \
	}
