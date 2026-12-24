/*
 * monoMove.h -- how kohzuCtl, kohzuCtl_soft, ml_monoCtl and hrCtl watch a move
 *
 * A limit switch met on the way stops all motors, once. C defect: a closed
 * switch did so whenever it was looked at, so that kohzuCtl, kohzuCtl_soft and
 * hrCtl stopped motors at rest once a second for good, and none of the four
 * let a motor leave its switch.
 *
 * A program defines
 *	MOTORS_DONE	no motor moves
 *	LS_CLOSED	LS_BITS of all motors
 *	LS_AHEAD	LS_BITS of the switches its commands lead towards
 *	LS_READ		pvGet of every switch
 */
#define LS_BITS(MOTOR, HIGH, LOW) ((MOTOR)*((HIGH) != 0) + 2*(MOTOR)*((LOW) != 0))

/* The motors rest and their switches were read after they stopped: *Dmov may
 * arrive ahead of the switch that ended the motion. */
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

#define LS_COMMANDED	lsSeen = LS_CLOSED & ~LS_AHEAD; limitStop = NO_LIMIT; atRest = 0
#define LS_MOVING	lsSeen = lsSeen & LS_CLOSED

#define LS_STARTED	(atRest && !MOTORS_DONE)
#define LS_START	atRest = 0; if (limitStop == LIMIT_STOPPED) limitStop = LIMIT_RESTARTED
#define LS_ENDED	(!atRest && MOTORS_DONE)
#define LS_END		LS_READ; atRest = 1
#define LS_REST		lsSeen = LS_CLOSED; \
			if (limitStop == LIMIT_RESTARTED && !(lsMet & lsSeen)) limitStop = NO_LIMIT; \
			if (limitStop != NO_LIMIT) limitStop = LIMIT_STOPPED
