program kohzuCtl  ("P=nda, M_THETA=m9, M_Y=m10, M_Z=m11, GEOM=1")

/* arguments on the command line  :
 * 
 * ex.  seq &kohzuCtl, "P=nda, M_THETA=m9, M_Y=m10, M_Z=m11"
 *
 *      P       - prefix     
 *      M_THETA - motor record for Theta    
 *      M_Y    - motor record for Y       
 *      M_Z    - motor record for Z       
 */


/*   EDITS & MODIFICATIONS ...
 *
 *
 * 06-02-95 nda   created 
 * 07-24-95 nda   made interaction with Kohzu independent of actual motors
 * 08-15-95 tmm   reversed positive sense of Y motion
 * 08-17-95 tmm   frozen motors take zero time to "move"
 * 08-18-95 tmm   don't put speeds to frozen motors
 * 01-24-96 tmm   v2.0 made compatible with SNL 1.9
 * 02-23-96 tmm   v2.1 added "Freeze Y" to "{P}KohzuMode2MO" (ccMode)
 * 02-26-96 tmm   v2.2 added Use/Set support.
 * 02-26-96 tmm   v2.3 many changes to make things work right in "Set" mode.
 * ??-??-?? tmm   v2.4 debug output.
 * 04-21-97 tmm   v2.5 don't check limits for frozen motion
 * 03-06-98 tmm   v2.6 removed redundant pvPut(thetaMotCmd), write kohzuMovingBO
 *                before telling motors to move, so it can be used as an
 *                overall "busy" flag for the monochromator.
 * 07-07-98 tmm   v3.0 use KohzuMoving busy record. (Database asserts "busy", we
 *                assert "done"; this allows dbPutNotify to detect completion).
 *                Combined two monochromator geometries (kohzu/PSL & kohzu2).
 * 11-02-00 tmm   v3.1 if a motor is frozen, ignore its limit conditions
 * 12-12-03 tmm   v3.2 Converted to EPICS 3.14 OSI.  Fixed long-standing bug:
 *                if thetaMotRdbk changed by small amount, program didn't react
 *                The problem was a single event flag tested in two state sets
 *                (though cleared in only one).  Now only one ss tests the event
 *                and it posts a different event thetaMotRdbkPseudo_mon to alert
 *                the other ss.
 * 05-22-26 mdw   Added monitor for busy for case when user set energy, lambda,
 *                or theta to old value (happends in Bluesky).  Previously, 
 *                system would hang when user set control value to old control:
 *                system busy would be set, ST program wouldn't run as the value
 *                of the control hadn't changed so busy would never be unset.
 */

/* The first to be told again. Nobody can write a name, so an event behind the
 * first one tells of a new connection. */
string  ours;
assign  ours to "{P}KohzuThetaPvSI.NAME";
monitor ours;
evflag	lineCut;
sync	ours lineCut;

/* General Purpose PV's used by sequence */
short kohzuCtlDebug;
assign  kohzuCtlDebug to "{P}KohzuCtlDebug"; 
monitor kohzuCtlDebug;

string  seqMsg1;
assign  seqMsg1 to "{P}KohzuSeqMsg1SI"; 

string  seqMsg2;
assign  seqMsg2 to "{P}KohzuSeqMsg2SI"; 

short   opAlert;
assign  opAlert to "{P}KohzuAlertBO";

short   opAck;
assign  opAck to "{P}KohzuOperAckBO";
monitor opAck;

/* {P}KohzuPutBO is the user's "Move" button.  If {P}KohzuModeBO==0, user
 * can write whatever values he wants to whatever fields, and set
 * {P}KohzuPutBO=1 to say "make it so".
 */
short   putVals; 
assign  putVals to "{P}KohzuPutBO";
monitor putVals;
short   putCleared;
assign  putCleared to "{P}KohzuPutBO";

/* {P}KohzuModeBO is the user's "Manual/Auto" menu.  If {P}KohzuModeBO==0,
 * nothing happens to motors until the user sets {P}KohzuPutBO=1.  If
 * {P}KohzuModeBO==1, we respond directly to changes in {P}BraggEAO, etc. 
 */
short   autoMode;
assign  autoMode to "{P}KohzuModeBO";
monitor autoMode;

/* Menu: Normal, Channel Cut, Freeze Z, Freeze Y */
short   ccMode;
assign  ccMode to "{P}KohzuMode2MO";
monitor ccMode;

short   kohzuMoving; 
assign  kohzuMoving to "{P}KohzuMoving";
monitor kohzuMoving;
evflag  kMbusy;
sync    kohzuMoving kMbusy;
short   movingNow;
assign  movingNow to "{P}KohzuMoving";

short   kohzuDone; 

/* crystal configuration */
double  H;
assign  H to "{P}BraggHAO";
monitor H;
evflag  H_mon;
sync    H H_mon;

double  K;
assign  K to "{P}BraggKAO";
monitor K;
evflag  K_mon;
sync    K K_mon;

double  L;
assign  L to "{P}BraggLAO";
monitor L;
evflag  L_mon;
sync    L L_mon;

double  A;
assign  A to "{P}BraggAAO";
monitor A;
evflag  A_mon;
sync    A A_mon;

double  D;
assign  D to "{P}Bragg2dSpacingAO";

/* E, Lambda, and Theta */
/* C defect: monitored E and lambda themselves, so an event landing
 * between a pass's assign and its put, such as the clamp a lattice
 * change's DRVH/DRVL puts post, was put as the pass's value. EReq and
 * lambdaReq bring the events, ASK reads the value. */
double  E;
assign  E to "{P}BraggEAO";

double  EReq;
assign  EReq to "{P}BraggEAO";
monitor EReq;
evflag  E_mon;
syncQ    EReq E_mon 100;

double  EHi;
assign  EHi to "{P}BraggEAO.DRVH";

double  ELo;
assign  ELo to "{P}BraggEAO.DRVL";

double  ERdbk;
assign  ERdbk to "{P}BraggERdbkAO";

double  lambda;
assign  lambda to "{P}BraggLambdaAO";

double  lambdaReq;
assign  lambdaReq to "{P}BraggLambdaAO";
monitor lambdaReq;
evflag  lambda_mon;
syncQ    lambdaReq lambda_mon 100;

double  lambdaHi;
assign  lambdaHi to "{P}BraggLambdaAO.DRVH";

double  lambdaLo;
assign  lambdaLo to "{P}BraggLambdaAO.DRVL";

double  lambdaRdbk;
assign  lambdaRdbk to "{P}BraggLambdaRdbkAO";

/* C defect: monitored theta itself, so a theta event landing after
 * thChanged clamped it, such as the unclamped echo of the put that led
 * there, replaced the theta calcMovements moved to. thetaReq
 * brings the events, ASK reads the value. */
double  theta;
assign  theta to "{P}BraggThetaAO";

double  thetaReq;
assign  thetaReq to "{P}BraggThetaAO";
monitor thetaReq;
evflag  theta_mon;
syncQ    thetaReq theta_mon 100;

double  thetaHi;
assign  thetaHi to "{P}BraggThetaAO.DRVH";

double  thetaLo;
assign  thetaLo to "{P}BraggThetaAO.DRVL";

double  thetaRdbk;
assign  thetaRdbk to "{P}BraggThetaRdbkAO";

/* The following are "soft" PV's that contain motor information that is
 * either echoed to or echoed from the actual motor records. The reason
 * for these PV's is so the medm display can be independent from the
 * motor PV names
 */

string  thetaMotName;
assign  thetaMotName to "{P}KohzuThetaPvSI"; 

string  yMotName;
assign  yMotName to "{P}KohzuYPvSI"; 

string  zMotName;
assign  zMotName to "{P}KohzuZPvSI"; 

double  thetaMotCmdEcho;
assign  thetaMotCmdEcho to "{P}KohzuThetaCmdAO";

double  yMotCmdEcho;
assign  yMotCmdEcho to "{P}KohzuYCmdAO";

double  zMotCmdEcho;
assign  zMotCmdEcho to "{P}KohzuZCmdAO";

double  thetaMotRdbkEcho;
assign  thetaMotRdbkEcho to "{P}KohzuThetaRdbkAI";

double  yMotRdbkEcho;
assign  yMotRdbkEcho to "{P}KohzuYRdbkAI";

double  zMotRdbkEcho;
assign  zMotRdbkEcho to "{P}KohzuZRdbkAI";

double  thetaMotVelEcho;
assign  thetaMotVelEcho to "{P}KohzuThetaVelAI";

double  yMotVelEcho;
assign  yMotVelEcho to "{P}KohzuYVelAI";

double  zMotVelEcho;
assign  zMotVelEcho to "{P}KohzuZVelAI";

short   thetaDmovEcho;
assign  thetaDmovEcho to "{P}KohzuThetaDmovBI";

short   yDmovEcho;
assign  yDmovEcho to "{P}KohzuYDmovBI";

short   zDmovEcho;
assign  zDmovEcho to "{P}KohzuZDmovBI"; 

/* Confusion may result between the theta motor variables and the
 * user-entered theta. To eliminate confusion, variables associated
 * with the theta motor are named thetaMotXXXXX  unless it is clear they
 * refer to a motor (e.g. thSpeed, etc)
 */

short   thetaMotStop;
assign  thetaMotStop to "{P}{M_THETA}.STOP";
short   thetaStopTold;
assign  thetaStopTold to "{P}{M_THETA}.STOP";
monitor thetaStopTold;
evflag  thetaStop_mon;
syncQ    thetaStopTold thetaStop_mon 100;

short   yStop;
assign  yStop to "{P}{M_Y}.STOP";
short   yStopTold;
assign  yStopTold to "{P}{M_Y}.STOP";
monitor yStopTold;
evflag  yStop_mon;
syncQ    yStopTold yStop_mon 100;

short   zStop;
assign  zStop to "{P}{M_Z}.STOP";
short   zStopTold;
assign  zStopTold to "{P}{M_Z}.STOP";
monitor zStopTold;
evflag  zStop_mon;
syncQ    zStopTold zStop_mon 100;

short   thetaRests;
assign  thetaRests to "{P}{M_THETA}.DMOV";

short   thetaDmov;
assign  thetaDmov to "{P}{M_THETA}.DMOV";
monitor thetaDmov;
evflag  thetaDmov_mon;
sync    thetaDmov thetaDmov_mon;

short   yRests;
assign  yRests to "{P}{M_Y}.DMOV";

short   yDmov;
assign  yDmov to "{P}{M_Y}.DMOV";
monitor yDmov;
evflag  yDmov_mon;
sync    yDmov yDmov_mon;

short   zRests;
assign  zRests to "{P}{M_Z}.DMOV";

short   zDmov;
assign  zDmov to "{P}{M_Z}.DMOV";
monitor zDmov;
evflag  zDmov_mon;
sync    zDmov zDmov_mon;

/* LIMIT SWITCHES */
short   thetaHls;
short   thetaLls;
short   yHls;
short   yLls;
short   zHls;
short   zLls;


/* Use the following assignments for the real system */
%%  short  kohzuCtl_LS_TEST = 0;
assign  thetaHls to "{P}{M_THETA}.HLS";
assign  thetaLls to "{P}{M_THETA}.LLS";
assign  yHls to "{P}{M_Y}.HLS";
assign  yLls to "{P}{M_Y}.LLS";
assign  zHls to "{P}{M_Z}.HLS";
assign  zLls to "{P}{M_Z}.LLS";


/* Use the following assignment to simulate switches with soft PV's */
/*
%%  short  kohzuCtl_LS_TEST = 1;
assign  thetaHls to "{P}thetaSimHlsBI";
assign  thetaLls to "{P}thetaSimLlsBI";
assign  yHls to "{P}ySimHlsBI";
assign  yLls to "{P}ySimLlsBI";
assign  zHls to "{P}zSimHlsBI";
assign  zLls to "{P}zSimLlsBI";
*/

monitor thetaHls;
monitor thetaLls;
monitor yHls;
monitor yLls;
monitor zHls;
monitor zLls;

/* C defect: monitored the values calcMovements puts here, so the move
 * took what the PV held by then: the late echo of an earlier pass's put,
 * or a user's edit, driven at the speeds computed for the calculated
 * value. The move goes where calcMovements put; an edit before it is
 * dropped. */
double  thetaMotDesired;
assign  thetaMotDesired to "{P}KohzuThetaSetAO";

double  yMotDesired;
assign  yMotDesired to "{P}KohzuYSetAO";
double  yMotDesiredHi;
assign  yMotDesiredHi to "{P}KohzuYSetAO.DRVH";
double  yMotDesiredLo;
assign  yMotDesiredLo to "{P}KohzuYSetAO.DRVL";

double  zMotDesired;
assign  zMotDesired to "{P}KohzuZSetAO";

double  thetaMotHiLim;
assign  thetaMotHiLim to "{P}{M_THETA}.HLM";
monitor thetaMotHiLim;
evflag  thetaMotHiLim_mon;
sync    thetaMotHiLim thetaMotHiLim_mon;

double  thetaMotLoLim;
assign  thetaMotLoLim to "{P}{M_THETA}.LLM";
monitor thetaMotLoLim;
evflag  thetaMotLoLim_mon;
sync    thetaMotLoLim thetaMotLoLim_mon;

double  yMotHiLim;
assign  yMotHiLim to "{P}{M_Y}.HLM";
monitor yMotHiLim;

double  yMotLoLim;
assign  yMotLoLim to "{P}{M_Y}.LLM";
monitor yMotLoLim;

double  zMotHiLim;
assign  zMotHiLim to "{P}{M_Z}.HLM";
monitor zMotHiLim;

double  zMotLoLim;
assign  zMotLoLim to "{P}{M_Z}.LLM";
monitor zMotLoLim;

double  thetaMotCmd;
assign  thetaMotCmd to "{P}{M_THETA}";

double  yMotCmd;
assign  yMotCmd to "{P}{M_Y}";

double  zMotCmd;
assign  zMotCmd to "{P}{M_Z}";

double  thetaMotWas;
double  thetaMotRested;
double  thetaMotCmdMon;
assign  thetaMotCmdMon to "{P}{M_THETA}";
monitor thetaMotCmdMon;
evflag  thetaMotCmdMon_mon;
sync    thetaMotCmdMon thetaMotCmdMon_mon;

double  yMotWas;
double  yMotRested;
double  yMotCmdMon;
assign  yMotCmdMon to "{P}{M_Y}";
monitor yMotCmdMon;
evflag  yMotCmdMon_mon;
sync    yMotCmdMon yMotCmdMon_mon;

double  zMotWas;
double  zMotRested;
double  zMotCmdMon;
assign  zMotCmdMon to "{P}{M_Z}";
monitor zMotCmdMon;
evflag  zMotCmdMon_mon;
sync    zMotCmdMon zMotCmdMon_mon;

double  thTime;
double  oldThSpeed;
assign  oldThSpeed to "{P}{M_THETA}.VELO";
double  newThSpeed;
double  thSpeed;
assign  thSpeed to "{P}{M_THETA}.VELO";
monitor thSpeed;
evflag  thetaMotVel_mon;
sync    thSpeed thetaMotVel_mon;

double  yTime;
double  oldYSpeed;
assign  oldYSpeed to "{P}{M_Y}.VELO";
double  newYSpeed;
double  ySpeed;
assign  ySpeed to "{P}{M_Y}.VELO";
monitor ySpeed;
evflag  yMotVel_mon;
sync    ySpeed yMotVel_mon;

double  zTime;
double  oldZSpeed;
assign  oldZSpeed to "{P}{M_Z}.VELO";
double  newZSpeed;
double  zSpeed;
assign  zSpeed to "{P}{M_Z}.VELO";
monitor zSpeed;
evflag  zMotVel_mon;
sync    zSpeed zMotVel_mon;

/* C defect: put thSpeed, ySpeed and zSpeed themselves, which are
 * monitored: the echo of the previous speed put could land before a put,
 * which then wrote that speed. The puts go through these. */
double  thSpeedCmd;
assign  thSpeedCmd to "{P}{M_THETA}.VELO";

double  ySpeedCmd;
assign  ySpeedCmd to "{P}{M_Y}.VELO";

double  zSpeedCmd;
assign  zSpeedCmd to "{P}{M_Z}.VELO";

short speedControl;
assign  speedControl to "{P}KohzuSpeedCtrl";
monitor speedControl;

double  thetaMotRdbk;
assign  thetaMotRdbk to "{P}{M_THETA}.RBV";
monitor thetaMotRdbk;
evflag  thetaMotRdbk_mon;
sync    thetaMotRdbk thetaMotRdbk_mon;
evflag  thetaMotRdbkPseudo_mon;

double  yMotRdbk;
assign  yMotRdbk to "{P}{M_Y}.RBV";
monitor yMotRdbk;
evflag  yMotRdbk_mon;
sync    yMotRdbk yMotRdbk_mon;

double  zMotRdbk;
assign  zMotRdbk to "{P}{M_Z}.RBV";
monitor zMotRdbk;
evflag  zMotRdbk_mon;
sync    zMotRdbk zMotRdbk_mon;

/* Set/Use support */
short   useSetMode;
assign  useSetMode to "{P}KohzuUseSetBO";
monitor useSetMode;
evflag  useSetMode_mon;
sync    useSetMode useSetMode_mon;

short   thetaMotSet;
assign  thetaMotSet to "{P}{M_THETA}.SET";
monitor thetaMotSet;
evflag  thetaMotSet_mon;
sync    thetaMotSet thetaMotSet_mon;

short   yMotSet;
assign  yMotSet to "{P}{M_Y}.SET";
monitor yMotSet;
evflag  yMotSet_mon;
sync    yMotSet yMotSet_mon;

short   zMotSet;
assign  zMotSet to "{P}{M_Z}.SET";
monitor zMotSet;
evflag  zMotSet_mon;
sync    zMotSet zMotSet_mon;

/* C defect: put useSetMode and the motor .SET flags themselves, which
 * are monitored: the echo of the previous put could land before a put,
 * which then wrote that flag. The puts, and updateSet's gets, go
 * through these. */
short   useSetModeCmd;
assign  useSetModeCmd to "{P}KohzuUseSetBO";

short   thetaMotSetCmd;
assign  thetaMotSetCmd to "{P}{M_THETA}.SET";

short   yMotSetCmd;
assign  yMotSetCmd to "{P}{M_Y}.SET";

short   zMotSetCmd;
assign  zMotSetCmd to "{P}{M_Z}.SET";

/* Each flag as updateSet last put or took it, and the one it mirrors. */
short   useSetModeLast;
double  useSetModeAt;
short   thetaMotSetLast;
short   yMotSetLast;
short   zMotSetLast;
short   mirrorSet;

/* tweaking PV's */
double  ETweakVal;
assign  ETweakVal to "{P}BraggETweakAI";
monitor ETweakVal;

short   ETweakInc;
assign  ETweakInc to "{P}BraggEIncBO";
monitor ETweakInc;

short   ETweakDec;
assign  ETweakDec to "{P}BraggEDecBO";
monitor ETweakDec;

double  LTweakVal;
assign  LTweakVal to "{P}BraggLambdaTweakAI";
monitor LTweakVal;

short   LTweakInc;
assign  LTweakInc to "{P}BraggLambdaIncBO";
monitor LTweakInc;

short   LTweakDec;
assign  LTweakDec to "{P}BraggLambdaDecBO";
monitor LTweakDec;

double  thTweakVal;
assign  thTweakVal to "{P}BraggThetaTweakAI";
monitor thTweakVal;

short   thTweakInc;
assign  thTweakInc to "{P}BraggThetaIncBO";
monitor thTweakInc;

short   thTweakDec;
assign  thTweakDec to "{P}BraggThetaDecBO";
monitor thTweakDec;

/* yOffset (y dist from incident/exit beams to center of rotation) */
double  yOffset;
assign  yOffset to "{P}Kohzu_yOffsetAO";
monitor yOffset;
evflag  yOffset_mon;
sync    yOffset yOffset_mon;

double  yOffsetHi;
assign  yOffsetHi to "{P}Kohzu_yOffsetAO.DRVH";

double  yOffsetLo;
assign  yOffsetLo to "{P}Kohzu_yOffsetAO.DRVL";

double  yOffsetInit;
assign  yOffsetInit to "{P}Kohzu_yOffsetAO";

%%#include <string.h>
%%#include <math.h>

%%double kohzuCtl_calc2dSpacing();
%%char *kohzuCtl_pmacP;
%%char *kohzuCtl_pmacM;
%%char *kohzuCtl_pmacGEOM;
short geom;

short  causedMove;
short  initSeq;
short  initSeqDone;
float  avg;
double nint;
double hc;
double radConv;
double temp;

int riskAverse;
double prev_E;
double prev_theta;
double prev_lambda;
double prev_thetaMotDesired;
double prev_yMotDesired;
double prev_zMotDesired;
int willViolateLimit;
#define MOVING	kohzuMoving
#include "monoMove.h"
#define DONE	kohzuDone
#define STARTED	initSeqDone
#define SETPOINTS	ASK(ASKED_THETA, theta, thetaReq, theta_mon, thetaLo, thetaHi); \
	ASK(ASKED_LAMBDA, lambda, lambdaReq, lambda_mon, lambdaLo, lambdaHi); \
	ASK(ASKED_E, E, EReq, E_mon, ELo, EHi); \
	THE_LAST_COUNTS
#define SHOWN(EACH) \
	EACH(EHi) EACH(ELo) EACH(lambdaHi) EACH(lambdaLo) EACH(thetaHi) \
	EACH(thetaLo) EACH(D) EACH(thetaMotDesired) EACH(yMotDesired) EACH(zMotDesired) \
	EACH(thetaRdbk) EACH(lambdaRdbk) EACH(ERdbk) EACH(thetaMotRdbkEcho) EACH(yMotRdbkEcho) \
	EACH(zMotRdbkEcho) EACH(thetaMotVelEcho) EACH(yMotVelEcho) EACH(zMotVelEcho) EACH(thetaMotCmdEcho) \
	EACH(yMotCmdEcho) EACH(zMotCmdEcho) EACH(thetaDmovEcho) EACH(yDmovEcho) EACH(zDmovEcho)
#define ASKED_FOR(EACH)	EACH(E) EACH(lambda) EACH(theta) EACH(kohzuMoving)
#define BUTTONS(EACH) \
	EACH(PUT_BUTTON, putVals) EACH(E_INC, ETweakInc) EACH(E_DEC, ETweakDec) \
	EACH(L_INC, LTweakInc) EACH(L_DEC, LTweakDec) EACH(TH_INC, thTweakInc) \
	EACH(TH_DEC, thTweakDec)
double	HUsed, KUsed, LUsed, AUsed;
#define LATTICE_TYPED \
	(CHANGED(H_mon, H, HUsed) || CHANGED(K_mon, K, KUsed) \
	|| CHANGED(L_mon, L, LUsed) || CHANGED(A_mon, A, AUsed))
#define USE_LATTICE \
	USE(H_mon, H, HUsed); USE(K_mon, K, KUsed); \
	USE(L_mon, L, LUsed); USE(A_mon, A, AUsed)
double	thetaHiUsed, thetaLoUsed;
#define LIMITS_TYPED \
	((efTest(thetaMotHiLim_mon) || efTest(thetaMotLoLim_mon)) && (!(thetaLo > 0) \
	|| !SAME(thetaMotHiLim, thetaHiUsed) || !SAME(thetaMotLoLim, thetaLoUsed)))
#define USE_LIMITS \
	USE(thetaMotHiLim_mon, thetaMotHiLim, thetaHiUsed); \
	USE(thetaMotLoLim_mon, thetaMotLoLim, thetaLoUsed)
double	offsetUsed, rdbkUsed;
#define OFFSET_TYPED	CHANGED(yOffset_mon, yOffset, offsetUsed)
#define USE_OFFSET	USE(yOffset_mon, yOffset, offsetUsed)
#define RDBK_TOLD	CHANGED(thetaMotRdbk_mon, thetaMotRdbk, rdbkUsed)
#define USE_RDBK	USE(thetaMotRdbk_mon, thetaMotRdbk, rdbkUsed)
#define SETPOINTS_TOLD	(efTest(E_mon) || efTest(lambda_mon) || efTest(theta_mon))
#define TWEAKED	(TWEAKS_AFTER(NO_PUT, 0) != 0)
#define TWEAKS_AFTER(PASS, ELSE) \
	E_TWEAKS_AFTER(PASS, \
	FIRST(TH_INC, PRESSED(TH_INC, thTweakInc), PASS, \
	FIRST(TH_DEC, PRESSED(TH_DEC, thTweakDec), PASS, ELSE)))
#define TYPED_AFTER(PASS) \
	FIRST(FOR_LATTICE, LATTICE_TYPED, PASS, \
	FIRST(FOR_SETPOINT, asked, PASS, \
	TWEAKS_AFTER(PASS, \
	FIRST(FOR_OFFSET, OFFSET_TYPED, PASS, PUT_NOW))))
#define TAKEN(WHAT, X)	X
#define BACK_TO(WHAT, PREV)	PREV
/* What belongs to theta: the other setpoints, and where the motors go. */
#define ANGLES	\
	SHOW(ASKED_LAMBDA, lambda, D*sin(theta/radConv)); \
	SHOW(ASKED_E, E, hc/lambda);
#define TARGETS	\
	thetaMotDesired = theta; \
	if (geom == 1) { \
		yMotDesired = -yOffset/cos(theta/radConv); \
		zMotDesired = yOffset/sin(theta/radConv); \
	} else { \
		yMotDesired = yOffset/(2*cos(theta/radConv)); \
		zMotDesired = yOffset/(2*sin(theta/radConv)); \
	}
#define LS_THETA	1
#define LS_Y	4
#define LS_Z	16
#define MOTORS_DONE	(AT_REST(LS_THETA, thetaDmov) \
	&& AT_REST(LS_Y, yDmov) \
	&& AT_REST(LS_Z, zDmov))
#define MOTORS_LOST	(LOST(LS_THETA, thetaMotCmd, thetaMotDesired, thetaMotWas) \
	| LOST(LS_Y, yMotCmd, yMotDesired, yMotWas) \
	| LOST(LS_Z, zMotCmd, zMotDesired, zMotWas))
#define STOPS_LOST \
	(STOP_LOST(LS_THETA, thetaMotStop) || \
	 STOP_LOST(LS_Y, yStop) || \
	 STOP_LOST(LS_Z, zStop))
#define STOPS_TOLD	(efTest(thetaStop_mon) || efTest(yStop_mon) || efTest(zStop_mon))
#define HEAR_STOPS \
	HEAR_STOP(LS_THETA, thetaStopTold, thetaMotStop, thetaMotCmd, thetaMotCmdMon, thetaMotDesired, thetaMotWas, thetaMotRested); \
	HEAR_STOP(LS_Y, yStopTold, yStop, yMotCmd, yMotCmdMon, yMotDesired, yMotWas, yMotRested); \
	HEAR_STOP(LS_Z, zStopTold, zStop, zMotCmd, zMotCmdMon, zMotDesired, zMotWas, zMotRested)
#define LS_CLOSED	(LS_BITS(LS_THETA, thetaHls, thetaLls) \
	| LS_BITS(LS_Y, yHls, yLls) | LS_BITS(LS_Z, zHls, zLls))
#define READ_MOTORS	READ_MOTOR(LS_THETA, thetaRests, thetaMotRdbk, thetaHls, thetaLls); \
	READ_MOTOR(LS_Y, yRests, yMotRdbk, yHls, yLls); \
	READ_MOTOR(LS_Z, zRests, zMotRdbk, zHls, zLls)
#define LS_AHEAD	((useSetMode == 0) * \
	(LS_BITS(LS_THETA, thetaMotDesired > thetaMotRdbk, thetaMotDesired < thetaMotRdbk) \
	| LS_BITS(LS_Y, yMotDesired > yMotRdbk, yMotDesired < yMotRdbk) \
	| LS_BITS(LS_Z, zMotDesired > zMotRdbk, zMotDesired < zMotRdbk)))
#define SPEEDS_BACK	SPEED_BACK(LS_THETA, thSpeedCmd, oldThSpeed); \
	SPEED_BACK(LS_Y, ySpeedCmd, oldYSpeed); \
	SPEED_BACK(LS_Z, zSpeedCmd, oldZSpeed)

ss kohzuCtl {
state init {
	when () {
		initSeq = 0;
		riskAverse = 0;	/* don't set to manual mode for limit errors */
	} state initSequence
}

state initSequence {
	when (initSeq == 0) {
		if (kohzuCtlDebug) %%printf("kohzuCtl:initSequence:initSeq=0\n");
		USE_LATTICE;
		pvGet(E);
		pvGet(lambda);
		pvGet(theta);
		hc = 12.3984244;
		radConv = 57.2958;
		ANSWER(PUT_BUTTON, putVals);
		TO_MANUAL;
		ANSWER(ACK_BUTTON, opAck);
		/* C defect: strcpy and strcat wrote P and M_* unbounded into the
		 * 40-byte names, past them when the two exceed 39 chars. */
%{
		kohzuCtl_pmacP = seq_macValueGet(ssId,"P");
		kohzuCtl_pmacM = seq_macValueGet(ssId,"M_THETA");
		if (kohzuCtl_pmacP == 0 || kohzuCtl_pmacM == 0) {
			sprintf(thetaMotName,"??????");
		} else {
			snprintf(thetaMotName, sizeof(thetaMotName), "%s%s", kohzuCtl_pmacP, kohzuCtl_pmacM);
		}
		kohzuCtl_pmacM = seq_macValueGet(ssId,"M_Y");
		if (kohzuCtl_pmacP == 0 || kohzuCtl_pmacM == 0) {
			sprintf(yMotName,"??????");
		} else {
			snprintf(yMotName, sizeof(yMotName), "%s%s", kohzuCtl_pmacP, kohzuCtl_pmacM);
		}
		kohzuCtl_pmacM = seq_macValueGet(ssId,"M_Z");
		if (kohzuCtl_pmacP == 0 || kohzuCtl_pmacM == 0) {
			sprintf(zMotName,"??????");
		} else {
			snprintf(zMotName, sizeof(zMotName), "%s%s", kohzuCtl_pmacP, kohzuCtl_pmacM);
		}
		kohzuCtl_pmacGEOM = seq_macValueGet(ssId,"GEOM");
		geom = 1;
		if (*kohzuCtl_pmacGEOM == '2') geom = 2;
}%
		if (geom == 1) {
			yOffsetHi = 17.5 + .000001;
			pvPut(yOffsetHi);
			yOffsetLo = 17.5 - .000001;
			pvPut(yOffsetLo);
			yOffset = 17.5;
			/* C defect: put yOffset itself, which is monitored: the
			 * yOffsetLo put clamps VAL to 17.499999 and posts it, and that
			 * event could land before the put, which then wrote 17.499999. */
			yOffsetInit = 17.5;
			pvPut(yOffsetInit);
			yMotDesiredHi = 0.;
			pvPut(yMotDesiredHi);
			yMotDesiredLo = -35;
			pvPut(yMotDesiredLo);
		} else {
			yMotDesiredHi = 60.;
			pvPut(yMotDesiredHi);
			yMotDesiredLo = 0.;
			pvPut(yMotDesiredLo);
		}
		pvPut(thetaMotName);
		pvPut(yMotName);
		pvPut(zMotName);
		initSeq = 1;
	} state dInputChanged

	when (initSeq == 1) {
		if (kohzuCtlDebug) %%printf("kohzuCtl:initSequence:initSeq=1\n");
		initSeq = 2;
	} state chkMotorLimits

	when (initSeq == 2) {
		if (kohzuCtlDebug) %%printf("kohzuCtl:initSequence:initSeq=2\n");
		initSeq = 3;
		lsSeen = LS_CLOSED;
		limitStop = NO_LIMIT;
		kohzuDone = 1;
	} state updateRdbk

	when ((initSeq == 3) && delay(1.)) {
		if (kohzuCtlDebug) %%printf("kohzuCtl:initSequence:initSeq=3\n");
		sprintf(seqMsg1, "Kohzu Control Ready");
		pvPut(seqMsg1);
		sprintf(seqMsg2, " ");
		pvPut(seqMsg2);
		initSeqDone=1;
		theta = thetaMotRdbk;
		pvPut(theta);
	} state thChanged
}

state waitForCmndEnter {
	option -t;	/* hearing something does not start the delay anew */
	entry {
		LOOK;
	}
	when (STOPS_TOLD || UNSEEN) {
		LOOK;
	} state waitForCmndEnter

	when (initSeqDone && delay(.1)) {
		if (kohzuCtlDebug) %%printf("kohzuCtl:waitForCmndEnter:initSeqDone\n");
		efClear(kMbusy);
	} state waitForCmndReady

	when (!initSeqDone) {
	} state initSequence
}

/* C defect: busyChanged's Done arm, taken on the echo of the pvPut of
 * kohzuMoving below, and the opAck arm went back through waitForCmndEnter,
 * whose efClear drops the Busy of a move put in its delay. They come here. */
state waitForCmndReady {
	when () {
		thetaMotRdbkEcho = thetaMotRdbk;
		pvPut(thetaMotRdbkEcho);
		yMotRdbkEcho = yMotRdbk;
		pvPut(yMotRdbkEcho);
		zMotRdbkEcho = zMotRdbk;
		pvPut(zMotRdbkEcho);
		thetaMotVelEcho = thSpeed;
		pvPut(thetaMotVelEcho);
		yMotVelEcho = ySpeed;
		pvPut(yMotVelEcho);
		zMotVelEcho = zSpeed;
		pvPut(zMotVelEcho);
		thetaMotCmdEcho = thetaMotCmdMon;
		pvPut(thetaMotCmdEcho);
		yMotCmdEcho = yMotCmdMon;
		pvPut(yMotCmdEcho);
		zMotCmdEcho = zMotCmdMon;
		pvPut(zMotCmdEcho);
		thetaDmovEcho = thetaDmov;
		pvPut(thetaDmovEcho);
		yDmovEcho = yDmov;
		pvPut(yDmovEcho);
		zDmovEcho = zDmov;
		pvPut(zDmovEcho);
		if (IN_AUTO || useSetMode) {
			thetaRdbk = thetaMotRdbk;
			pvPut(thetaRdbk);
			lambdaRdbk = D*sin(thetaRdbk/radConv);
			pvPut(lambdaRdbk);
			ERdbk = hc/lambdaRdbk;
			pvPut(ERdbk);
		}
		ANSWER(ACK_BUTTON, opAck);
		if (kohzuCtlDebug) %%printf("kohzuCtl:waitForCmndEnter: kohzuMoving=%d; kohzuDone=%d\n", kohzuMoving, kohzuDone);
		READY_FOR_REQUESTS;
		if (MOVING_ENDS) {
			if (kohzuCtlDebug) %%printf("kohzuCtl:waitForCmndEnter: asserting 'done'.\n");
			kohzuMoving=0;
			pvPut(kohzuMoving);
		}
		/* store previous values, in case we have to restore them */
		KEEP_SETPOINTS;
		willViolateLimit = 0;
	} state waitForCmnd  
}

state waitForCmnd {
	option -t;	/* hearing something does not start the delay anew */
	when (STOPS_TOLD) {
	} state waitForCmndReady

	when (LATTICE_TYPED) {
		if (kohzuCtlDebug) %%printf("kohzuCtl:waitForCmnd:HKLA_mon\n");
		sprintf(seqMsg1, "Lattice Spacing Changed");
		pvPut(seqMsg1);
		sprintf(seqMsg2, " ");
		pvPut(seqMsg2);
		USE_LATTICE;
	} state dInputChanged

	when (LIMITS_TYPED) {
		if (kohzuCtlDebug) %%printf("kohzuCtl:waitForCmnd:thetaMotXxLim_mon\n");
		sprintf(seqMsg1, "Theta Motor Soft Limits Changed");
		pvPut(seqMsg1);
		sprintf(seqMsg2, " ");
		pvPut(seqMsg2);
		USE_LIMITS;
	} state thetaLimits

	when (RDBK_TOLD) {
		USE_RDBK;
		if (kohzuCtlDebug) %%printf("kohzuCtl:waitForCmnd:thetaMotRdbk_mon\n");
		efSet(thetaMotRdbkPseudo_mon);
	} state updateRdbk

	when (asked || SETPOINTS_TOLD) {
		LOOK;
	} state request

	when (CUT && OURS_HERE && delay(.1)) {
		LINE_BACK;
		efClear(kMbusy);
	} state waitForCmndReady

	when (!CUT && efTestAndClear(kMbusy)) {
		if (kohzuCtlDebug) %%printf("kohzuCtl:waitForCmnd:kMbusy\n");
		movingNow = MOVING; pvGet(movingNow);
		LOOK;
	} state busyChanged

	when (UNSEEN) {
		LOOK;
	} state waitForCmnd

	when (sped && !causedMove && delay(1.)) {
		SPEEDS_BACK;
	} state waitForCmndReady

	when (PUT_PRESSED && delay(.1)) {
		if (kohzuCtlDebug) %%printf("kohzuCtl:waitForCmnd:putVals\n");
	} state calcSpeeds

	when (TWEAKED) {
		if (kohzuCtlDebug) %%printf("kohzuCtl:waitForCmnd:Tweak\n");
		button = TWEAKS_AFTER(NO_PUT, 0);
	} state tweak

	when (OFFSET_TYPED) {
		USE_OFFSET;
		if (kohzuCtlDebug) %%printf("kohzuCtl:waitForCmnd:yOffset_mon\n");
	} state offsetChanged

	when (MOTORS_DONE && lsSeen != LS_CLOSED) {
		lsSeen = LS_CLOSED;
	} state waitForCmnd

	when (STANDS(ACK_BUTTON, opAck)) {
		if (kohzuCtlDebug) %%printf("kohzuCtl:waitForCmnd:opAck\n");
		limitStop = NO_LIMIT;
		opAlert = 0;
		pvPut(opAlert);
		sprintf(seqMsg1, " ");
		pvPut(seqMsg1);
		sprintf(seqMsg2, " ");
		pvPut(seqMsg2);
	} state waitForCmndReady
}

state offsetChanged {
	when () {
		TO_MANUAL;
		/* C defect: sprintf wrote this %f message unbounded into the 40-byte
		 * seqMsg1, past it for a yOffset of 1e12 or more, or -1e11 or less. */
		%%snprintf(seqMsg1, sizeof(seqMsg1), "y offset changed to %f", yOffset);
		pvPut(seqMsg1);
		sprintf(seqMsg2, "Set to Manual Mode");
		pvPut(seqMsg2);
	} state calcMovements
}

state request {
	when (asked == ASKED_E) {
		if (kohzuCtlDebug) %%printf("kohzuCtl:waitForCmnd:E_mon\n");
		OPEN(E);
	} state eChanged

	when (asked == ASKED_LAMBDA) {
		if (kohzuCtlDebug) %%printf("kohzuCtl:waitForCmnd:lambda_mon\n");
		OPEN(lambda);
	} state lChanged

	when (asked == ASKED_THETA) {
		if (kohzuCtlDebug) %%printf("kohzuCtl:waitForCmnd:theta_mon\n");
		OPEN(theta);
	} state thChanged

	when (asked == ASKED_AGAIN) {
		asked = 0;
	} state thChanged

	when () {
	} state waitForCmnd
}

state tweak {
	when (button == E_INC || button == E_DEC) {
		if (kohzuCtlDebug) %%printf("kohzuCtl:tweak:E+\n");
		temp = E + ETweakVal * (button == E_INC ? 1 : -1);
		REQUESTS;
		if ((temp>=ELo) && (temp<=EHi)) {
			GIVE(ASKED_E, E, temp);
			kohzuDone = 0;
		} else {
			sprintf(seqMsg1, "E tweak exceeds limit");
			pvPut(seqMsg1);
			opAlert = 1;
			pvPut(opAlert);
		}
		if (button == E_INC) {
			ANSWER(E_INC, ETweakInc);
		} else {
			ANSWER(E_DEC, ETweakDec);
		}
	} state eChanged

	when (button == L_INC || button == L_DEC) {
		if (kohzuCtlDebug) %%printf("kohzuCtl:tweak:L\n");
		temp = lambda + LTweakVal * (button == L_INC ? 1 : -1);
		REQUESTS;
		if ((temp>=lambdaLo) && (temp<=lambdaHi)) {
			GIVE(ASKED_LAMBDA, lambda, temp);
			kohzuDone = 0;
		} else {
			sprintf(seqMsg1, "Lambda tweak exceeds limit");
			pvPut(seqMsg1);
			opAlert = 1;
			pvPut(opAlert);
		}
		if (button == L_INC) {
			ANSWER(L_INC, LTweakInc);
		} else {
			ANSWER(L_DEC, LTweakDec);
		}
	} state lChanged

	when (button == TH_INC || button == TH_DEC) {
		if (kohzuCtlDebug) %%printf("kohzuCtl:tweak:th\n");
		temp = theta + thTweakVal * (button == TH_INC ? 1 : -1);
		REQUESTS;
		if ((temp>=thetaLo) && (temp<=thetaHi)) {
			GIVE(ASKED_THETA, theta, temp);
			kohzuDone = 0;
		} else {
			sprintf(seqMsg1, "Theta tweak exceeds limit");
			pvPut(seqMsg1);
			opAlert = 1;
			pvPut(opAlert);
		}
		if (button == TH_INC) {
			ANSWER(TH_INC, thTweakInc);
		} else {
			ANSWER(TH_DEC, thTweakDec);
		}
	} state thChanged

	when () {
	} state waitForCmnd
}

state dInputChanged {
	when () {
		if (kohzuCtlDebug) %%printf("kohzuCtl:dInputChanged\n");
		TO_MANUAL;
		sprintf(seqMsg2, "Set to Manual Mode");
		pvPut(seqMsg2);
		D = kohzuCtl_calc2dSpacing();
		pvPut(D);
		pvPut(seqMsg1);
		lambdaHi = D*sin(thetaHi/radConv);
		pvPut(lambdaHi);
		lambdaLo = D*sin(thetaLo/radConv);
		pvPut(lambdaLo);
		EHi = hc/lambdaLo;
		pvPut(EHi);
		ELo = hc/lambdaHi;
		pvPut(ELo);
		pvPut(opAlert);
		ASK_AGAIN;
	} state request
}

state thetaLimits {
	when () {
		if (kohzuCtlDebug) %%printf("kohzuCtl:thetaLimits\n");
		thetaHi = thetaMotHiLim;
		thetaLo = thetaMotLoLim;
		if (thetaHi > 89.0) {
			thetaHi = 89.0;
			sprintf(seqMsg2, "ThetaHiLim > 89 deg. (Using 89 deg.)");
			pvPut(seqMsg2);
		}
		if (thetaLo < 1.0) {
			thetaLo = 1.0;
			sprintf(seqMsg2, "ThetaLoLim < 1 deg. (Using 1 deg.)");
			pvPut(seqMsg2);
		}
		pvPut(thetaHi);
		pvPut(thetaLo);
		lambdaHi = D*sin(thetaHi/radConv);
		pvPut(lambdaHi);
		lambdaLo = D*sin(thetaLo/radConv);
		pvPut(lambdaLo);
		EHi = hc/lambdaLo;
		pvPut(EHi);
		ELo = hc/lambdaHi;
		pvPut(ELo);
		if (OUTSIDE(theta, thetaLo, thetaHi)) {
			theta = CLAMPED(theta, thetaLo, thetaHi);
			TARGETS;
			pvPut(thetaMotDesired);
			pvPut(yMotDesired);
			pvPut(zMotDesired);
			REQUESTS;
			ANGLES;
		}
	} state checkDone
}

/* When any of the controls (E, lambda, theta)  have values set that are equal
 * to the previous value, PV monitors aren't called (unless the MDEL field set 
 * to -1) but the Busy PV does get activated. A SNL evflag has been added
 * for the busy and the following state added to handle this situation.       */
state busyChanged {
	when (asked) {
	} state request
	when (movingNow > 0) {
		if (kohzuCtlDebug) %%printf("kohzuCtl:busyChanged\n to Moving but unclear why");
		kohzuDone = 0;
	} state eChanged
	when () {
		if (kohzuCtlDebug) %%printf("kohzuCtl:busyChanged\n to Done");
	} state waitForCmndReady
}
	
state eChanged {
	when () { 
		if (kohzuCtlDebug) %%printf("kohzuCtl:eChanged\n");
		REQUESTS;
		GIVE(ASKED_LAMBDA, lambda, hc/E);
	} state lChanged
}

state lChanged {
	when (lambda > D) {
		if (kohzuCtlDebug) %%printf("kohzuCtl:lChanged: lambda>D\n");
		/* Don't change Theta, notify operator */
		sprintf(seqMsg1, "Wavelength > 2d spacing.");
		pvPut(seqMsg1);
		opAlert = 1;
		pvPut(opAlert);
	} state thChanged 

	when () {
		if (kohzuCtlDebug) %%printf("kohzuCtl:lChanged\n");
		REQUESTS;
		GIVE(ASKED_THETA, theta, radConv * asin(lambda/D));
	} state thChanged
}

state thChanged {
	when () {
		if (kohzuCtlDebug) %%printf("kohzuCtl:thChanged\n");
		REQUESTS;
		if ((theta <= thetaLo) || (theta >= thetaHi)) {
			sprintf(seqMsg1, "Theta constrained to LIMIT");
			pvPut(seqMsg1);
			opAlert = 1;
			pvPut(opAlert);
			SHOW(ASKED_THETA, theta, theta < thetaLo ? thetaLo : theta > thetaHi ? thetaHi : theta);
			if (riskAverse) {
				TO_MANUAL;
				sprintf(seqMsg2, "Set to Manual Mode");
				pvPut(seqMsg2);
			} else {
				willViolateLimit = 1;
			}
		}
		ANGLES;

		/* Update the readback values as well */
		thetaRdbk = thetaMotRdbk;
		lambdaRdbk = D * sin(thetaRdbk/radConv);
		ERdbk = hc/lambdaRdbk;
		pvPut(thetaRdbk);
		pvPut(lambdaRdbk);
		pvPut(ERdbk);
	} state calcMovements
}

state calcMovements {
	when () {
		if (kohzuCtlDebug) %%printf("kohzuCtl:calcMovements\n");

		/* Calculate new Y and Z, check against limits */
		TARGETS;
		if (ccMode != 1 && ccMode != 3 &&
		   ((yMotDesired < yMotLoLim)||(yMotDesired > yMotHiLim))) {
			sprintf(seqMsg1, "Y will exceed soft limits");
			pvPut(seqMsg1);
			opAlert = 1;
			pvPut(opAlert);
			if (riskAverse) {
				sprintf(seqMsg2, "Setting to Manual Mode");
				pvPut(seqMsg2);
				opAlert = 1;
				pvPut(opAlert);
				TO_MANUAL;
			} else {
				willViolateLimit = 1;
			}
		}
		if (ccMode != 1 && ccMode != 2 &&
		   ((zMotDesired < zMotLoLim)||(zMotDesired > zMotHiLim))) {
			sprintf(seqMsg1, "Z will exceed soft limits");
			pvPut(seqMsg1);
			opAlert = 1;
			pvPut(opAlert);
			if (riskAverse) {
				sprintf(seqMsg2, "Setting to Manual Mode");
				pvPut(seqMsg2);
				opAlert = 1;
				pvPut(opAlert);
				TO_MANUAL;
			} else {
				willViolateLimit = 1;
			}
		}
		pvPut(thetaMotDesired);
		pvPut(yMotDesired);
		pvPut(zMotDesired);
	} state calcSpeeds
}

/* C defect: Put drove with the speeds computed when the value was typed, also
 * after a motor or its speed had changed. */
state calcSpeeds {
	when () {
		/* C defect: took the old speeds from thSpeed, ySpeed and zSpeed, whose
		 * monitors can still hold the previous move's speed after its restore,
		 * which this move's restore then put back. */
		SPEEDS_BACK;
		READ_SPEED(LS_THETA, oldThSpeed);
		READ_SPEED(LS_Y, oldYSpeed);
		READ_SPEED(LS_Z, oldZSpeed);
		/* C defect: divided by each motor's speed, which speed control
		 * itself sets to 0 for a motor with no travel. A zero speed gave
		 * an inf time, which made every speed 0, or 0/0, a NaN, which
		 * failed every comparison below and left the Z branch dividing by
		 * a zTime of 0 or NaN. A motor with no speed takes zero time. */
		thTime = 0.0;
		if (oldThSpeed > 0) thTime = fabs(theta-thetaMotRdbk)/oldThSpeed;
		yTime = 0.0;
		if (oldYSpeed > 0) yTime = fabs(yMotDesired-yMotRdbk)/oldYSpeed;
		zTime = 0.0;
		if (oldZSpeed > 0) zTime = fabs(zMotDesired-zMotRdbk)/oldZSpeed;
		/* Frozen motors take zero time to move. (tmm) */
		if (ccMode == 1) {
			/* channel-cut mode: Y,Z frozen */
			yTime = 0.0;
			zTime = 0.0;
		} else if (ccMode == 2) {
			/* Z frozen */
			zTime = 0.0;
		} else if (ccMode == 3) {
			/* Y frozen */
			yTime = 0.0;
		}
		/*** Test for longest time ***/
		if ((thTime >= yTime) && (thTime >= zTime)) {
			newThSpeed = oldThSpeed;
			/* C defect: divided Y's and Z's travel by thTime when it was 0,
			 * putting 0/0, a NaN, into their VELO when no motor had to move. */
			if (thTime > 0) {
				newYSpeed = fabs(yMotDesired-yMotRdbk)/thTime;
				newZSpeed = fabs(zMotDesired-zMotRdbk)/thTime;
			} else {
				newYSpeed = oldYSpeed;
				newZSpeed = oldZSpeed;
			}
		} else if ((yTime >= thTime) && (yTime >= zTime)) {
			newThSpeed = fabs(theta-thetaMotRdbk)/yTime;
			newYSpeed = oldYSpeed;
			newZSpeed = fabs(zMotDesired-zMotRdbk)/yTime;
		} else {
			newThSpeed = fabs(theta-thetaMotRdbk)/zTime;
			newYSpeed = fabs(yMotDesired-yMotRdbk)/zTime;
			newZSpeed = oldZSpeed;
		}

	} state moveKohzu
}

state moveKohzu {
	entry {
		if (!willViolateLimit) {
			LOOK_FOR_PUT;
			LOOK_FOR_STOP;
			KEEP_SETPOINTS;
		}
	}
	when (willViolateLimit) {
		COMMAND_IGNORED;
		kohzuDone = 1;
	} state waitForCmndEnter

	when (IS_HELD && putPass == NO_PUT) {
		kohzuDone = 1;
	} state waitForCmndEnter

	/* What was typed before Put goes first. */
	when (putPass == FOR_LATTICE) {
	} state waitForCmndReady

	when (putPass == FOR_SETPOINT) {
	} state request

	when (FOR_TWEAK) {
		button = putPass;
	} state tweak

	when (putPass == FOR_OFFSET) {
		USE_OFFSET;
	} state offsetChanged

	when (IN_AUTO || putPass == PUT_NOW || useSetMode) {
		if (kohzuCtlDebug) %%printf("kohzuCtl:moveKohzu:auto|put\n");
		if (speedControl && !sped && oldThSpeed >= 0 && oldYSpeed >= 0 && oldZSpeed >= 0) {
			SPEED(LS_THETA, thSpeedCmd, newThSpeed);
			if (ccMode == 0 || ccMode == 2) {
				SPEED(LS_Y, ySpeedCmd, newYSpeed);
			}
			if (ccMode == 0 || ccMode == 3) {
				SPEED(LS_Z, zSpeedCmd, newZSpeed);
			}
		}
		MOVE_BEGINS;
		if (!useSetMode) {
			WITHIN(thetaMotDesired, thetaMotHiLim, thetaMotLoLim, "Theta will exceed soft limits");
			if (ccMode == 0 || ccMode == 2) {
				WITHIN(yMotDesired, yMotHiLim, yMotLoLim, "Y will exceed soft limits");
			}
			if (ccMode == 0 || ccMode == 3) {
				WITHIN(zMotDesired, zMotHiLim, zMotLoLim, "Z will exceed soft limits");
			}
		}
		DRIVE(LS_THETA, thetaMotCmd, thetaMotDesired, thetaMotCmdMon, thetaMotWas, thetaRests, thetaMotRested, pvPut(thetaMotCmd));
		if (ccMode == 0 || ccMode == 2) {
			DRIVE(LS_Y, yMotCmd, yMotDesired, yMotCmdMon, yMotWas, yRests, yMotRested, pvPut(yMotCmd));
		}
		if (ccMode == 0 || ccMode == 3) {
			DRIVE(LS_Z, zMotCmd, zMotDesired, zMotCmdMon, zMotWas, zRests, zMotRested, pvPut(zMotCmd));
		}
		TAKE_PUT;
		LOOK_FOR_LOST(MOTORS_LOST);
		HEAR_STOPS;
		if (refused) {
			RECALL(LS_THETA, thetaMotStop);
			RECALL(LS_Y, yStop);
			RECALL(LS_Z, zStop);
			MOVE_REFUSED;
		} else if (pressed) {
			TELL_STOPPED;
		}
		kohzuDone = 0;
		causedMove = 1;
		LS_COMMANDED;
	} state updateRdbk

	when (1) {
		if (kohzuCtlDebug) %%printf("kohzuCtl:moveKohzu\n");
		TAKEN_WITH_PUT;
	} state waitForCmndEnter
}

state checkDone {
	when (MOTORS_DONE) {
		if (kohzuCtlDebug) %%printf("kohzuCtl:checkDone: done\n");
	} state waitForCmndEnter

	when (!MOTORS_DONE) {
		if (kohzuCtlDebug) %%printf("kohzuCtl:checkDone: not done\n");
	} state updateRdbk

}

state updateRdbk {
	when (willViolateLimit == 1) {
	} state waitForCmndEnter

	when (thetaMotRdbk == 0) {
		if (kohzuCtlDebug) %%printf("kohzuCtl:updateRdbk:thetaMotRdbk==0\n");
		sprintf(seqMsg1, "Theta Motor Readback is 0 !");
		pvPut(seqMsg1);
		sprintf(seqMsg2, "Monochromator stopped");
		pvPut(seqMsg2);
		opAlert = 1;
		pvPut(opAlert);
	} state waitForCmndEnter

	when (PRESSED_ON_THE_WAY) {
		HEAR_ON_THE_WAY;
	} state updateRdbk

	when (LS_STARTED) {
		LS_START;
	} state updateRdbk

	when (LS_ENDED) {
		LS_END;
	} state updateRdbk

	/* when (thetaDmov && yDmov && zDmov) {  */  /* on linux, some motor readback monitors arrive after *Dmov */
	when (atRest && MOTORS_DONE && delay(0.01)) {
		if (kohzuCtlDebug) %%printf("kohzuCtl:updateRdbk:*Dmov (done=%d,moving=%d)\n", kohzuDone, kohzuMoving);
		/* C defect: cleared behind the puts, and with it a readback told during them. */
		USE_RDBK;
		thetaRdbk = thetaMotRdbk;
		lambdaRdbk = D * sin(thetaRdbk/radConv);
		ERdbk = hc/lambdaRdbk;
		pvPut(thetaRdbk);
		pvPut(lambdaRdbk);
		pvPut(ERdbk);
		kohzuDone = 1;
		LS_REST;
		efSet(thetaMotRdbkPseudo_mon);
		if (kohzuCtlDebug) %%printf("kohzuCtl:updateRdbk: done\n");
	} state thetaMotStopped


	when (LS_HIT(LS_THETA)) {
		if (kohzuCtlDebug) %%printf("kohzuCtl:updateRdbk: Th limit switch\n");
		sprintf(seqMsg1, "Theta Motor hit a limit switch!");
		pvPut(seqMsg1);
		opAlert = 1;
		pvPut(opAlert);
		TO_MANUAL;
		sprintf(seqMsg2, "Setting to Manual Mode");
		pvPut(seqMsg2);
	} state stopKohzu

	/* Ignore Y limit switches in "channel-cut" and "freeze-y" modes */
	when ((ccMode != 1) && (ccMode != 3) && LS_HIT(LS_Y)) {
		if (kohzuCtlDebug) %%printf("kohzuCtl:updateRdbk: Y limit switch\n");
		sprintf(seqMsg1, "Y Motor hit a limit switch!");
		pvPut(seqMsg1);
		opAlert = 1;
		pvPut(opAlert);
		TO_MANUAL;
		sprintf(seqMsg2, "Setting to Manual Mode");
		pvPut(seqMsg2);
	} state stopKohzu

	/* Ignore Z limit switches in "channel-cut" and "freeze-z" modes */
	when ((ccMode != 1) && (ccMode != 2) && LS_HIT(LS_Z)) {
		if (kohzuCtlDebug) %%printf("kohzuCtl:updateRdbk: Z limit switch\n");
		sprintf(seqMsg1, "Z Motor hit a limit switch!");
		pvPut(seqMsg1);
		opAlert = 1;
		pvPut(opAlert);
		TO_MANUAL;
		sprintf(seqMsg2, "Setting to Manual Mode");
		pvPut(seqMsg2);
	} state stopKohzu

	when (!MOTORS_DONE && STOPS_LOST) {
		STOP_AGAIN(LS_THETA, thetaMotStop, thetaRests);
		STOP_AGAIN(LS_Y, yStop, yRests);
		STOP_AGAIN(LS_Z, zStop, zRests);
	} state stoppedKohzuWait

	when (!MOTORS_DONE && delay(.1)) {
		if (kohzuCtlDebug>1) %%printf("kohzuCtl:updateRdbk:moving\n");
		LS_MOVING;
		thetaRdbk = thetaMotRdbk;
		lambdaRdbk = D * sin(thetaRdbk/radConv);
		ERdbk = hc/lambdaRdbk;
		pvPut(thetaRdbk);
		pvPut(lambdaRdbk);
		pvPut(ERdbk);
	} state updateRdbk
}

state thetaMotStopped {
	when (causedMove) {
		if (kohzuCtlDebug) %%printf("kohzuCtl:thetaMotStopped:causedMove (done=%d,moving=%d)\n", kohzuDone, kohzuMoving);
		/* C defect: asked speedControl again, so that speed control switched off
		 * in a move left the motors at the speeds of that move. */
		SPEEDS_BACK;
		if (kohzuCtlDebug) %%printf("kohzuCtl:thetaMotStopped: ySpeed = %f\n", ySpeed);
		if (!refused && limitStop == NO_LIMIT) {
			LOOK_FOR_LOST(MOTORS_LOST);
			if (refused) {
				MOVE_REFUSED;
			}
		}
		HOLD_REQUESTS(STRAYED(LS_THETA, thetaMotCmd, thetaMotDesired)
			|| STRAYED(LS_Y, yMotCmd, yMotDesired)
			|| STRAYED(LS_Z, zMotCmd, zMotDesired));
		causedMove = 0;
		sent = 0;
	} state waitForCmndEnter

	/* Someone moved the Theta motor directly */
	when (!causedMove) {
		if (kohzuCtlDebug) %%printf("kohzuCtl:thetaMotStopped:!causedMove (done=%d,moving=%d)\n", kohzuDone, kohzuMoving);
		if (initSeqDone) {
			REQUESTS;
			opAlert = 1;
			pvPut(opAlert);
			if (limitStop == NO_LIMIT) {
				sprintf(seqMsg1, "Only Theta Motor Moved");
				pvPut(seqMsg1);
				sprintf(seqMsg2, "Hit MOVE to Adjust Y & Z");
				pvPut(seqMsg2);
			}
			TO_MANUAL;
			HOLD_PUT;
		}
		GIVE(ASKED_THETA, theta, thetaMotRdbk);
		GIVE(ASKED_LAMBDA, lambda, D*sin(theta/radConv));
		GIVE(ASKED_E, E, hc/lambda);
	} state thChanged
}

state chkMotorLimits {
	when () {
		if (kohzuCtlDebug) %%printf("kohzuCtl:chkMotorLimits\n");
		opAlert = 0;
		thetaRdbk = thetaMotRdbk;
		lambdaRdbk = D * sin(thetaRdbk/radConv);
		ERdbk = hc/lambdaRdbk;
		pvPut(thetaRdbk);
		pvPut(lambdaRdbk);
		pvPut(ERdbk);

		if (ccMode != 1 && ccMode != 3) {
			if (yMotRdbk == 0) {
				sprintf(seqMsg1, "Y Readback of 0 not reasonable");
				pvPut(seqMsg1);
				opAlert = 1;
			}
			if ((yMotRdbk < yMotLoLim) || (yMotRdbk > yMotHiLim)) {
				sprintf(seqMsg1, "Y Readback outside Motor Limits");
				pvPut(seqMsg1);
				opAlert = 1;
			}
		}
		if (ccMode != 1 && ccMode != 2) {
			if (zMotRdbk == 0) {
				sprintf(seqMsg1, "Z Readback of 0 not reasonable");
				pvPut(seqMsg1);
				opAlert = 1;
			}
			if ((zMotRdbk < zMotLoLim)||(zMotRdbk > zMotHiLim)) {
				sprintf(seqMsg1, "Z Readback outside Motor Limits");
				pvPut(seqMsg1);
				opAlert = 1;
			}
		}
		if (thetaMotRdbk == 0) {
			sprintf(seqMsg1, "Theta Readback of 0 not reasonable");
			pvPut(seqMsg1);
			opAlert = 1;
		}
		if ((thetaMotRdbk<thetaMotLoLim)||(thetaMotRdbk>thetaMotHiLim)) {
			sprintf(seqMsg1, "Theta Readback outside Motor Limits");
			pvPut(seqMsg1);
			opAlert = 1;
		}
		if (opAlert) {
			pvPut(opAlert);
			TO_MANUAL;
			sprintf(seqMsg2, "Set to Manual Mode");
			pvPut(seqMsg2);
		}
	} state chkMotorLimitsExit
}

state chkMotorLimitsExit {
	option -t;	/* hearing something does not start the delay anew */
	when (!opAlert) {
		if (kohzuCtlDebug) %%printf("kohzuCtl:chkMotorLimitsExit: OK\n");
		pvPut(opAlert);
		sprintf(seqMsg1, "All motors within limits");
		pvPut(seqMsg1);
	} state waitForCmndEnter

	when (opAlert && STOPS_TOLD) {
		HEAR_STOPS;
	} state chkMotorLimitsExit

	when (opAlert && delay(2.)) {
		if (kohzuCtlDebug) %%printf("kohzuCtl:chkMotorLimitsExit: opAlert\n");
		pvPut(opAlert);
		sprintf(seqMsg2, "Modify Motor Positions/Limits");
		pvPut(seqMsg2);          
	} state chkMotorLimits
}

state stopKohzu {
	when () {
		if (kohzuCtlDebug) %%printf("kohzuCtl:stopKohzu\n");
		LS_STOP;
		STOP_MOTOR(LS_THETA, thetaMotStop);
		STOP_MOTOR(LS_Y, yStop);
		STOP_MOTOR(LS_Z, zStop);
	} state stoppedKohzuWait
}

state stoppedKohzuWait {
	when(delay(1.)) {
		if (kohzuCtlDebug) %%printf("kohzuCtl:stoppedKohzuWait\n");
	} state updateRdbk
}

} /* end of state set kohzuCtl  */


/**************************************************************************
 *
 * This State Set keeps the motor independent fields updated 
 *
 **************************************************************************/
ss updatePsuedo {
state init {
	when () {
		efClear(lineCut);
	} state update
}

state update {
	when (!efTest(lineCut) && !OURS_HERE) {
		efSet(lineCut);
	} state update

	when (efTestAndClear(thetaMotRdbkPseudo_mon)) {
		thetaMotRdbkEcho = thetaMotRdbk;
		pvPut(thetaMotRdbkEcho);
	} state update

	when (efTestAndClear(yMotRdbk_mon)) {
		yMotRdbkEcho = yMotRdbk;
		pvPut(yMotRdbkEcho);
	} state update

	when (efTestAndClear(zMotRdbk_mon)) {
		zMotRdbkEcho = zMotRdbk;
		pvPut(zMotRdbkEcho);
	} state update

	when (efTestAndClear(thetaMotVel_mon)) {
		thetaMotVelEcho = thSpeed;
		pvPut(thetaMotVelEcho);
	} state update

	when (efTestAndClear(yMotVel_mon)) {
		yMotVelEcho = ySpeed;
		pvPut(yMotVelEcho);
	} state update

	when (efTestAndClear(zMotVel_mon)) {
		zMotVelEcho = zSpeed;
		pvPut(zMotVelEcho);
	} state update

	when (efTestAndClear(thetaMotCmdMon_mon)) {
		thetaMotCmdEcho = thetaMotCmdMon;
		pvPut(thetaMotCmdEcho);
	} state update

	when (efTestAndClear(yMotCmdMon_mon)) {
		yMotCmdEcho = yMotCmdMon;
		pvPut(yMotCmdEcho);
	} state update

	when (efTestAndClear(zMotCmdMon_mon)) {
		zMotCmdEcho = zMotCmdMon;
		pvPut(zMotCmdEcho);
	} state update

	when (efTestAndClear(thetaDmov_mon)) {
		thetaDmovEcho = thetaDmov;
		pvPut(thetaDmovEcho);
	} state update

	when (efTestAndClear(yDmov_mon)) {
		yDmovEcho = yDmov;
		pvPut(yDmovEcho);
	} state update

	when (efTestAndClear(zDmov_mon)) {
		zDmovEcho = zDmov;
		pvPut(zDmovEcho);
	} state update
}
}

/**************************************************************************
 *
 * This State Set keeps the (calibration) set/use flag consistent
 * with the individual motor set/use flags.
 *
 **************************************************************************/
ss updateSet {
state init {
	when () {
		useSetModeLast = useSetMode;
		thetaMotSetLast = thetaMotSet;
		yMotSetLast = yMotSet;
		zMotSetLast = zMotSet;
	} state update
}

/* C defect: compared a flag's monitored value with the others', which
 * can hold the late echo of an earlier mirror put, and mirrored that
 * echo back as a new setting. An arm takes its flag only while the PV
 * still holds it, and mirror compares with the values updateSet last
 * put or took, never with a monitored one. */
state update {
	when (efTestAndClear(useSetMode_mon)) {
		SET_TOLD(useSetMode, useSetModeCmd, useSetModeLast, useSetModeAt);
		mirrorSet = useSetModeLast;
	} state mirror

	when (efTestAndClear(thetaMotSet_mon)) {
		thetaMotSetCmd = thetaMotSet; pvGet(thetaMotSetCmd);
		if (thetaMotSetCmd == thetaMotSet) thetaMotSetLast = thetaMotSet;
		mirrorSet = thetaMotSetLast;
	} state mirror

	when (efTestAndClear(yMotSet_mon)) {
		yMotSetCmd = yMotSet; pvGet(yMotSetCmd);
		if (yMotSetCmd == yMotSet) yMotSetLast = yMotSet;
		mirrorSet = yMotSetLast;
	} state mirror

	when (efTestAndClear(zMotSet_mon)) {
		zMotSetCmd = zMotSet; pvGet(zMotSetCmd);
		if (zMotSetCmd == zMotSet) zMotSetLast = zMotSet;
		mirrorSet = zMotSetLast;
	} state mirror
}

state mirror {
	when () {
		if (useSetModeLast != mirrorSet) {
			useSetModeLast = mirrorSet;
			useSetModeCmd = mirrorSet;
			pvPut(useSetModeCmd);
		}
		if (thetaMotSetLast != mirrorSet) {
			thetaMotSetLast = mirrorSet;
			thetaMotSetCmd = mirrorSet;
			pvPut(thetaMotSetCmd);
		}
		if (yMotSetLast != mirrorSet) {
			yMotSetLast = mirrorSet;
			yMotSetCmd = mirrorSet;
			pvPut(yMotSetCmd);
		}
		if (zMotSetLast != mirrorSet) {
			zMotSetLast = mirrorSet;
			zMotSetCmd = mirrorSet;
			pvPut(zMotSetCmd);
		}
	} state update
}
}

/***************************************************************************/
/***************************************************************************/
/*   C subroutines */

%{
double kohzuCtl_calc2dSpacing()
{

	double result;

	result = (2*A)/sqrt(H*H + K*K + L*L);

	/* determine validity of (H, K, L) */
	opAlert = 0;
	if (((fmod(H,2)) != (fmod(K,2))) || ((fmod(H,2)) != (fmod(L,2))))
		opAlert = 1;
	avg = (H+K+L)/2.0;
	/* C defect: nint was an int set by NINT(avg), a cast undefined once
	 * |avg| passes INT_MAX; a double from round() is the same value below
	 * that. */
	nint = round(avg);
	if ((fabs(avg-nint) <= .25) && (fmod(nint,2)))
		opAlert = 1;
	if (opAlert) {
		sprintf(seqMsg1, "(H,K,L) is 'forbidden' reflection");
	} else {
		sprintf(seqMsg1, "New d spacing");
	}
	return(result);
}


}%
