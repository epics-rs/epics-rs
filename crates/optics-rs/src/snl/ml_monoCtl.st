program ml_monoCtl  ("P=xxx:, M_THETA=m9, M_THETA2=m12, M_Y=m10, M_Z=m11, Y_OFF=35, GEOM=1")

/* arguments on the command line:
 * 
 * ex.  seq &ml_monoCtl, "P=xxx:, M_THETA=m9, M_THETA2=m12, M_Y=m10, M_Z=m11, Y_OFF=35, GEOM=1"
 *
 *      P        - prefix     
 *      M_THETA  - motor record for Theta    
 *      M_THETA2 - motor record for Theta2  
 *      M_Z      - motor record for Z   
 *      M_Y      - motor record for Y   
 *      Y_OFF    - Y offset
 *      GEOM     - monochromator geometry:
 *                 1: 7bma1
 *                 >1: not implemented   
 */


/*   EDITS & MODIFICATIONS ...
 *

 * 03-12-09 tmm   Adapted from kohzuCtl.st for multilayer monochromator
 */

/* The first to be told again. Nobody can write a name, so an event behind the
 * first one tells of a new connection. */
string  ours;
assign  ours to "{P}ml_monoThetaPv.NAME";
monitor ours;
evflag	lineCut;
sync	ours lineCut;

/* General Purpose PV's used by sequence */
short ml_monoCtlDebug;
assign  ml_monoCtlDebug to "{P}ml_monoCtlDebug"; 
monitor ml_monoCtlDebug;

string  seqMsg1;
assign  seqMsg1 to "{P}ml_monoSeqMsg1"; 

string  seqMsg2;
assign  seqMsg2 to "{P}ml_monoSeqMsg2"; 

short   opAlert;
assign  opAlert to "{P}ml_monoAlert";

short   opAck;
assign  opAck to "{P}ml_monoOperAck";
monitor opAck;

/* {P}ml_monoPut is the user's "Move" button.  If {P}ml_monoMode==0, user
 * can write whatever values he wants to whatever fields, and set
 * {P}ml_monoPut=1 to say "make it so".
 */
short   putVals; 
assign  putVals to "{P}ml_monoPut";
monitor putVals;
short   putCleared;
assign  putCleared to "{P}ml_monoPut";

/* {P}ml_monoMode is the user's "Manual/Auto" menu.  If {P}ml_monoMode==0,
 * nothing happens to motors until the user sets {P}ml_monoPut=1.  If
 * {P}ml_monoMode==1, we respond directly to changes in {P}ml_monoE, etc. 
 */
short   autoMode;
assign  autoMode to "{P}ml_monoMode";
monitor autoMode;

/* Menu: Normal, Channel Cut */
#define MODE_NORMAL 0
#define MODE_FREEZE_Z 1
short   ccMode;
assign  ccMode to "{P}ml_monoMode2";
monitor ccMode;

short   ml_monoMoving; 
assign  ml_monoMoving to "{P}ml_monoMoving";
monitor ml_monoMoving;
evflag  ml_monoMoving_mon;
sync    ml_monoMoving ml_monoMoving_mon;
short   movingNow;
assign  movingNow to "{P}ml_monoMoving";

short   ml_monoDone; 

/* crystal configuration */
double  Order;
assign  Order to "{P}ml_monoOrder";
monitor Order;
evflag  Order_mon;
sync    Order Order_mon;

double  D;
assign  D to "{P}ml_monoD";
monitor D;
evflag  D_mon;
sync    D D_mon;

double  TwoD;

/* E, Lambda, and Theta */
/* C defect: monitored E, lambda and theta themselves, so an event landing
 * between a pass's assign and its put, such as the clamp dInputChanged's
 * DRVH/DRVL puts post, was put as the pass's value, and a theta request
 * landing before calcMovements replaced the theta it moved to. EReq,
 * lambdaReq and thetaReq bring the events, ASK reads the value. */
double  E;
assign  E to "{P}ml_monoE";

double  EReq;
assign  EReq to "{P}ml_monoE";
monitor EReq;
evflag  E_mon;
syncQ    EReq E_mon 100;

double  EHi;
assign  EHi to "{P}ml_monoE.DRVH";

double  ELo;
assign  ELo to "{P}ml_monoE.DRVL";

double  ERdbk;
assign  ERdbk to "{P}ml_monoERdbk";

double  lambda;
assign  lambda to "{P}ml_monoLambda";

double  lambdaReq;
assign  lambdaReq to "{P}ml_monoLambda";
monitor lambdaReq;
evflag  lambda_mon;
syncQ    lambdaReq lambda_mon 100;

double  lambdaHi;
assign  lambdaHi to "{P}ml_monoLambda.DRVH";

double  lambdaLo;
assign  lambdaLo to "{P}ml_monoLambda.DRVL";

double  lambdaRdbk;
assign  lambdaRdbk to "{P}ml_monoLambdaRdbk";

double  theta;
assign  theta to "{P}ml_monoTheta";

double  thetaReq;
assign  thetaReq to "{P}ml_monoTheta";
monitor thetaReq;
evflag  theta_mon;
syncQ    thetaReq theta_mon 100;

double  thetaHi;
assign  thetaHi to "{P}ml_monoTheta.DRVH";

double  thetaLo;
assign  thetaLo to "{P}ml_monoTheta.DRVL";

double  thetaRdbk;
assign  thetaRdbk to "{P}ml_monoThetaRdbk";

/* The following are "soft" PV's that contain motor information that is
 * either echoed to or echoed from the actual motor records. The reason
 * for these PV's is so the medm display can be independent from the
 * motor PV names
 */

string  thetaMotName;
assign  thetaMotName to "{P}ml_monoThetaPv"; 

string  theta2MotName;
assign  theta2MotName to "{P}ml_monoTheta2Pv"; 

string  zMotName;
assign  zMotName to "{P}ml_monoZPv"; 

string  yMotName;
assign  yMotName to "{P}ml_monoYPv"; 

double  thetaMotCmdEcho;
assign  thetaMotCmdEcho to "{P}ml_monoThetaCmd";

double  theta2MotCmdEcho;
assign  theta2MotCmdEcho to "{P}ml_monoTheta2Cmd";

double  zMotCmdEcho;
assign  zMotCmdEcho to "{P}ml_monoZCmd";

double  thetaMotRdbkEcho;
assign  thetaMotRdbkEcho to "{P}ml_monoThetaRdbkEcho";

double  theta2MotRdbkEcho;
assign  theta2MotRdbkEcho to "{P}ml_monoTheta2RdbkEcho";

double  zMotRdbkEcho;
assign  zMotRdbkEcho to "{P}ml_monoZRdbk";

double  thetaMotVelEcho;
assign  thetaMotVelEcho to "{P}ml_monoThetaVel";

double  theta2MotVelEcho;
assign  theta2MotVelEcho to "{P}ml_monoTheta2Vel";

double  zMotVelEcho;
assign  zMotVelEcho to "{P}ml_monoZVel";

short   thetaDmovEcho;
assign  thetaDmovEcho to "{P}ml_monoThetaDmov";

short   theta2DmovEcho;
assign  theta2DmovEcho to "{P}ml_monoTheta2Dmov";

short   zDmovEcho;
assign  zDmovEcho to "{P}ml_monoZDmov"; 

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

short   theta2MotStop;
assign  theta2MotStop to "{P}{M_THETA2}.STOP";
short   theta2StopTold;
assign  theta2StopTold to "{P}{M_THETA2}.STOP";
monitor theta2StopTold;
evflag  theta2Stop_mon;
syncQ    theta2StopTold theta2Stop_mon 100;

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

short   theta2Rests;
assign  theta2Rests to "{P}{M_THETA2}.DMOV";

short   theta2Dmov;
assign  theta2Dmov to "{P}{M_THETA2}.DMOV";
monitor theta2Dmov;
evflag  theta2Dmov_mon;
sync    theta2Dmov theta2Dmov_mon;

short   zRests;
assign  zRests to "{P}{M_Z}.DMOV";

short   zDmov;
assign  zDmov to "{P}{M_Z}.DMOV";
monitor zDmov;
evflag  zDmov_mon;
sync    zDmov zDmov_mon;

/* LIMIT SWITCHES */
short   thetaHls;
assign  thetaHls to "{P}{M_THETA}.HLS";
monitor thetaHls;

short   thetaLls;
assign  thetaLls to "{P}{M_THETA}.LLS";
monitor thetaLls;

short   theta2Hls;
assign  theta2Hls to "{P}{M_THETA2}.HLS";
monitor theta2Hls;

short   theta2Lls;
assign  theta2Lls to "{P}{M_THETA2}.LLS";
monitor theta2Lls;

short   zHls;
assign  zHls to "{P}{M_Z}.HLS";
monitor zHls;

short   zLls;
assign  zLls to "{P}{M_Z}.LLS";
monitor zLls;

/* C defect: monitored the values calcMovements puts here, so the move
 * took what the PV held by then: the late echo of an earlier pass's put,
 * or a user's edit, driven at the speeds computed for the calculated
 * value. The move goes where calcMovements put; an edit before it is
 * dropped. */
double  thetaMotDesired;
assign  thetaMotDesired to "{P}ml_monoThetaSet";

double  theta2MotDesired;
assign  theta2MotDesired to "{P}ml_monoTheta2Set";

double  zMotDesired;
assign  zMotDesired to "{P}ml_monoZSet";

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

double  theta2MotHiLim;
assign  theta2MotHiLim to "{P}{M_THETA2}.HLM";
monitor theta2MotHiLim;
evflag  theta2MotHiLim_mon;
sync    theta2MotHiLim theta2MotHiLim_mon;

double  theta2MotLoLim;
assign  theta2MotLoLim to "{P}{M_THETA2}.LLM";
monitor theta2MotLoLim;
evflag  theta2MotLoLim_mon;
sync    theta2MotLoLim theta2MotLoLim_mon;

double  zMotHiLim;
assign  zMotHiLim to "{P}{M_Z}.HLM";
monitor zMotHiLim;

double  zMotLoLim;
assign  zMotLoLim to "{P}{M_Z}.LLM";
monitor zMotLoLim;

double  thetaMotCmd;
assign  thetaMotCmd to "{P}{M_THETA}";

double  theta2MotCmd;
assign  theta2MotCmd to "{P}{M_THETA2}";

double  zMotCmd;
assign  zMotCmd to "{P}{M_Z}";

double  thetaMotWas;
double  thetaMotRested;
double  thetaMotCmdMon;
assign  thetaMotCmdMon to "{P}{M_THETA}";
monitor thetaMotCmdMon;
evflag  thetaMotCmdMon_mon;
sync    thetaMotCmdMon thetaMotCmdMon_mon;

double  theta2MotWas;
double  theta2MotRested;
double  theta2MotCmdMon;
assign  theta2MotCmdMon to "{P}{M_THETA2}";
monitor theta2MotCmdMon;
evflag  theta2MotCmdMon_mon;
sync    theta2MotCmdMon theta2MotCmdMon_mon;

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

double  th2Time;
double  oldTh2Speed;
assign  oldTh2Speed to "{P}{M_THETA2}.VELO";
double  newTh2Speed;
double  th2Speed;
assign  th2Speed to "{P}{M_THETA2}.VELO";
monitor th2Speed;
evflag  theta2MotVel_mon;
sync    th2Speed theta2MotVel_mon;

double  zTime;
double  oldZSpeed;
assign  oldZSpeed to "{P}{M_Z}.VELO";
double  newZSpeed;
double  moveTime;
double  zSpeed;
assign  zSpeed to "{P}{M_Z}.VELO";
monitor zSpeed;
evflag  zMotVel_mon;
sync    zSpeed zMotVel_mon;

/* C defect: put thSpeed, th2Speed and zSpeed themselves, which are
 * monitored: the echo of the previous speed put could land before a put,
 * which then wrote that speed. The puts go through these. */
double  thSpeedCmd;
assign  thSpeedCmd to "{P}{M_THETA}.VELO";

double  th2SpeedCmd;
assign  th2SpeedCmd to "{P}{M_THETA2}.VELO";

double  zSpeedCmd;
assign  zSpeedCmd to "{P}{M_Z}.VELO";

double  thetaMotRdbk;
assign  thetaMotRdbk to "{P}{M_THETA}.RBV";
monitor thetaMotRdbk;
evflag  thetaMotRdbk_mon;
sync    thetaMotRdbk thetaMotRdbk_mon;
evflag  thetaMotRdbkPseudo_mon;

double  theta2MotRdbk;
assign  theta2MotRdbk to "{P}{M_THETA2}.RBV";
monitor theta2MotRdbk;
evflag  theta2MotRdbk_mon;
sync    theta2MotRdbk theta2MotRdbk_mon;
evflag  theta2MotRdbkPseudo_mon;

double  zMotRdbk;
assign  zMotRdbk to "{P}{M_Z}.RBV";
monitor zMotRdbk;
evflag  zMotRdbk_mon;
sync    zMotRdbk zMotRdbk_mon;

double  yMotRdbk;
assign  yMotRdbk to "{P}{M_Y}.RBV";
monitor yMotRdbk;
evflag  yMotRdbk_mon;
sync    yMotRdbk yMotRdbk_mon;

/* Set/Use support */
short   useSetMode;
assign  useSetMode to "{P}ml_monoUseSet";
monitor useSetMode;
evflag  useSetMode_mon;
sync    useSetMode useSetMode_mon;

short   thetaMotSet;
assign  thetaMotSet to "{P}{M_THETA}.SET";
monitor thetaMotSet;
evflag  thetaMotSet_mon;
sync    thetaMotSet thetaMotSet_mon;

short   theta2MotSet;
assign  theta2MotSet to "{P}{M_THETA2}.SET";
monitor theta2MotSet;
evflag  theta2MotSet_mon;
sync    theta2MotSet theta2MotSet_mon;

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
assign  useSetModeCmd to "{P}ml_monoUseSet";

short   thetaMotSetCmd;
assign  thetaMotSetCmd to "{P}{M_THETA}.SET";

short   theta2MotSetCmd;
assign  theta2MotSetCmd to "{P}{M_THETA2}.SET";

short   zMotSetCmd;
assign  zMotSetCmd to "{P}{M_Z}.SET";

/* Each flag as updateSet last put or took it, and the one it mirrors. */
short   useSetModeLast;
double  useSetModeAt;
short   thetaMotSetLast;
short   theta2MotSetLast;
short   zMotSetLast;
short   mirrorSet;

/* tweaking PV's */
double  ETweakVal;
assign  ETweakVal to "{P}ml_monoETweak";
monitor ETweakVal;

short   ETweakInc;
assign  ETweakInc to "{P}ml_monoEInc";
monitor ETweakInc;

short   ETweakDec;
assign  ETweakDec to "{P}ml_monoEDec";
monitor ETweakDec;

double  LTweakVal;
assign  LTweakVal to "{P}ml_monoLambdaTweak";
monitor LTweakVal;

short   LTweakInc;
assign  LTweakInc to "{P}ml_monoLambdaInc";
monitor LTweakInc;

short   LTweakDec;
assign  LTweakDec to "{P}ml_monoLambdaDec";
monitor LTweakDec;

double  thTweakVal;
assign  thTweakVal to "{P}ml_monoThetaTweak";
monitor thTweakVal;

short   thTweakInc;
assign  thTweakInc to "{P}ml_monoThetaInc";
monitor thTweakInc;

short   thTweakDec;
assign  thTweakDec to "{P}ml_monoThetaDec";
monitor thTweakDec;

/* yOffset (y dist from incident/exit beams to center of rotation) */
double  yOffset;
assign  yOffset to "{P}ml_mono_yOffset";
monitor yOffset;
evflag  yOffset_mon;
sync    yOffset yOffset_mon;

double  yOffsetHi;
assign  yOffsetHi to "{P}ml_mono_yOffset.DRVH";

double  yOffsetLo;
assign  yOffsetLo to "{P}ml_mono_yOffset.DRVL";

/* C defect: put yOffset itself, which is monitored and which both state
 * sets assign, so a yOffset event or the other state set's assignment
 * landing between an assignment and its put was put in its place. The
 * readback mirrors put yMotRdbkEcho; initSequence puts yOffsetInit. */
double  yMotRdbkEcho;
assign  yMotRdbkEcho to "{P}ml_mono_yOffset";

double  yOffsetInit;
assign  yOffsetInit to "{P}ml_mono_yOffset";

%%#include <string.h>
%%#include <math.h>
%%#include <stdlib.h>

%%double ml_monoCtl_calc2dSpacing();
%%char *ml_monoCtl_pmacP;
%%char *ml_monoCtl_pmacM;
%%char *ml_monoCtl_pmacGEOM;
%%char *ml_monoCtl_pmacY_OFF;
short geom;

short  causedMove;
short  initSeq;
short  initSeqDone;

double hc;
double radConv;
double temp;
#define MOVING	ml_monoMoving
#include "monoMove.h"
#define DONE	ml_monoDone
#define STARTED	initSeqDone
#define SETPOINTS	ASK(ASKED_THETA, theta, thetaReq, theta_mon, thetaLo, thetaHi); \
	ASK(ASKED_LAMBDA, lambda, lambdaReq, lambda_mon, lambdaLo, lambdaHi); \
	ASK(ASKED_E, E, EReq, E_mon, ELo, EHi); \
	THE_LAST_COUNTS
#define TAKEN(WHAT, X)	X
#define BACK_TO(WHAT, PREV)	PREV
#define SHOWN(EACH) \
	EACH(EHi) EACH(ELo) EACH(lambdaHi) EACH(lambdaLo) EACH(thetaHi) \
	EACH(thetaLo) EACH(thetaMotDesired) EACH(theta2MotDesired) EACH(zMotDesired) EACH(thetaRdbk) \
	EACH(lambdaRdbk) EACH(ERdbk) EACH(thetaMotRdbkEcho) EACH(theta2MotRdbkEcho) EACH(zMotRdbkEcho) \
	EACH(thetaMotVelEcho) EACH(theta2MotVelEcho) EACH(zMotVelEcho) EACH(thetaMotCmdEcho) EACH(theta2MotCmdEcho) \
	EACH(zMotCmdEcho) EACH(thetaDmovEcho) EACH(theta2DmovEcho) EACH(zDmovEcho)
#define ASKED_FOR(EACH)	EACH(E) EACH(lambda) EACH(theta) EACH(ml_monoMoving)
#define BUTTONS(EACH) \
	EACH(PUT_BUTTON, putVals) EACH(E_INC, ETweakInc) EACH(E_DEC, ETweakDec) \
	EACH(L_INC, LTweakInc) EACH(L_DEC, LTweakDec) EACH(TH_INC, thTweakInc) \
	EACH(TH_DEC, thTweakDec)
double	OrderUsed, DUsed;
#define LATTICE_TYPED \
	(CHANGED(Order_mon, Order, OrderUsed) || CHANGED(D_mon, D, DUsed))
#define USE_LATTICE \
	USE(Order_mon, Order, OrderUsed); USE(D_mon, D, DUsed)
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
double	theta2HiUsed, theta2LoUsed, rdbk2Used;
#define LIMITS2_TYPED \
	(CHANGED(theta2MotHiLim_mon, theta2MotHiLim, theta2HiUsed) \
	|| CHANGED(theta2MotLoLim_mon, theta2MotLoLim, theta2LoUsed))
#define USE_LIMITS2 \
	USE(theta2MotHiLim_mon, theta2MotHiLim, theta2HiUsed); \
	USE(theta2MotLoLim_mon, theta2MotLoLim, theta2LoUsed)
#define RDBK2_TOLD	CHANGED(theta2MotRdbk_mon, theta2MotRdbk, rdbk2Used)
#define USE_RDBK2	USE(theta2MotRdbk_mon, theta2MotRdbk, rdbk2Used)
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
/* What belongs to theta: the other setpoints, and where the motors go. */
#define ANGLES	\
	SHOW(ASKED_LAMBDA, lambda, TwoD*sin(theta/radConv)); \
	SHOW(ASKED_E, E, hc/lambda);
#define TARGETS	\
	thetaMotDesired = theta; \
	theta2MotDesired = theta; \
	if (geom == 1) { \
		zMotDesired = yOffset/tan(2*theta/radConv); \
	} else { \
		printf("ml_mono:calcMovements: unimplemented geom=%d\n", geom); \
	}
#define LS_THETA	1
#define LS_THETA2	4
#define LS_Z	16
#define MOTORS_DONE	(AT_REST(LS_THETA, thetaDmov) \
	&& AT_REST(LS_THETA2, theta2Dmov) \
	&& AT_REST(LS_Z, zDmov))
#define MOTORS_LOST	(LOST(LS_THETA, thetaMotCmd, thetaMotDesired, thetaMotWas) \
	| LOST(LS_THETA2, theta2MotCmd, theta2MotDesired, theta2MotWas) \
	| LOST(LS_Z, zMotCmd, zMotDesired, zMotWas))
#define STOPS_LOST \
	(STOP_LOST(LS_THETA, thetaMotStop) || \
	 STOP_LOST(LS_THETA2, theta2MotStop) || \
	 STOP_LOST(LS_Z, zStop))
#define STOPS_TOLD	(efTest(thetaStop_mon) || efTest(theta2Stop_mon) || efTest(zStop_mon))
#define HEAR_STOPS \
	HEAR_STOP(LS_THETA, thetaStopTold, thetaMotStop, thetaMotCmd, thetaMotCmdMon, thetaMotDesired, thetaMotWas, thetaMotRested); \
	HEAR_STOP(LS_THETA2, theta2StopTold, theta2MotStop, theta2MotCmd, theta2MotCmdMon, theta2MotDesired, theta2MotWas, theta2MotRested); \
	HEAR_STOP(LS_Z, zStopTold, zStop, zMotCmd, zMotCmdMon, zMotDesired, zMotWas, zMotRested)
#define LS_CLOSED	(LS_BITS(LS_THETA, thetaHls, thetaLls) \
	| LS_BITS(LS_THETA2, theta2Hls, theta2Lls) | LS_BITS(LS_Z, zHls, zLls))
#define READ_MOTORS	READ_MOTOR(LS_THETA, thetaRests, thetaMotRdbk, thetaHls, thetaLls); \
	READ_MOTOR(LS_THETA2, theta2Rests, theta2MotRdbk, theta2Hls, theta2Lls); \
	READ_MOTOR(LS_Z, zRests, zMotRdbk, zHls, zLls)
#define LS_AHEAD	((useSetMode == 0) * \
	(LS_BITS(LS_THETA, thetaMotDesired > thetaMotRdbk, thetaMotDesired < thetaMotRdbk) \
	| LS_BITS(LS_THETA2, theta2MotDesired > theta2MotRdbk, theta2MotDesired < theta2MotRdbk) \
	| LS_BITS(LS_Z, zMotDesired > zMotRdbk, zMotDesired < zMotRdbk)))
#define SPEEDS_BACK	SPEED_BACK(LS_THETA, thSpeedCmd, oldThSpeed); \
	SPEED_BACK(LS_THETA2, th2SpeedCmd, oldTh2Speed); \
	SPEED_BACK(LS_Z, zSpeedCmd, oldZSpeed)

ss ml_monoCtl {
state init {
	when () {
		initSeq = 0;
		hc = 12.3984244;
		radConv = 57.2958;

	} state initSequence
}

state initSequence {
	when (initSeq == 0) {
		if (ml_monoCtlDebug) %%printf("ml_monoCtl:initSequence:initSeq=0\n");
		USE_LATTICE;
		pvGet(E);
		pvGet(lambda);
		pvGet(theta);
		ANSWER(PUT_BUTTON, putVals);
		TO_MANUAL;
		ANSWER(ACK_BUTTON, opAck);

		/* C defect: strcpy and strcat wrote P and M_* unbounded into the
		 * 40-byte names, past them when the two exceed 39 chars. */
%{
		ml_monoCtl_pmacP = seq_macValueGet(ssId,"P");
		ml_monoCtl_pmacM = seq_macValueGet(ssId,"M_THETA");
		if (ml_monoCtl_pmacP == 0 || ml_monoCtl_pmacM == 0) {
			sprintf(thetaMotName,"None");
		} else {
			snprintf(thetaMotName, sizeof(thetaMotName), "%s%s", ml_monoCtl_pmacP, ml_monoCtl_pmacM);
		}

		ml_monoCtl_pmacM = seq_macValueGet(ssId,"M_THETA2");
		if (ml_monoCtl_pmacP == 0 || ml_monoCtl_pmacM == 0) {
			sprintf(theta2MotName,"None");
		} else {
			snprintf(theta2MotName, sizeof(theta2MotName), "%s%s", ml_monoCtl_pmacP, ml_monoCtl_pmacM);
		}

		ml_monoCtl_pmacM = seq_macValueGet(ssId,"M_Z");
		if (ml_monoCtl_pmacP == 0 || ml_monoCtl_pmacM == 0) {
			sprintf(zMotName,"None");
		} else {
			snprintf(zMotName, sizeof(zMotName), "%s%s", ml_monoCtl_pmacP, ml_monoCtl_pmacM);
		}

		ml_monoCtl_pmacM = seq_macValueGet(ssId,"M_Y");
		if (ml_monoCtl_pmacP == 0 || ml_monoCtl_pmacM == 0) {
			sprintf(yMotName,"None");
		} else {
			snprintf(yMotName, sizeof(yMotName), "%s%s", ml_monoCtl_pmacP, ml_monoCtl_pmacM);
		}

		/* We're going to use the y motor readback for yOffset */
		ml_monoCtl_pmacY_OFF = seq_macValueGet(ssId,"Y_OFF");
		yOffsetInit = atof(ml_monoCtl_pmacY_OFF);
		if ((yOffsetInit < 1) ||  (yOffsetInit > 60.))
			yOffsetInit = 35.;

		ml_monoCtl_pmacGEOM = seq_macValueGet(ssId,"GEOM");
		geom = 1;
		/* if (*ml_monoCtl_pmacGEOM == '2') geom = 2; */
}%

		yOffset = yOffsetInit;
		pvPut(yOffsetInit);
		if (geom == 1) {
		}
		pvPut(thetaMotName);
		pvPut(theta2MotName);
		pvPut(zMotName);
		pvPut(yMotName);
		initSeq = 1;
	} state dInputChanged

	when (initSeq == 1) {
		if (ml_monoCtlDebug) %%printf("ml_monoCtl:initSequence:initSeq=1\n");
		initSeq = 2;
	} state chkMotorLimits

	when (initSeq == 2) {
		if (ml_monoCtlDebug) %%printf("ml_monoCtl:initSequence:initSeq=2\n");
		initSeq = 3;
		lsSeen = LS_CLOSED;
		limitStop = NO_LIMIT;
		ml_monoDone = 1;
	} state updateRdbk

	when ((initSeq == 3) && delay(1.)) {
		if (ml_monoCtlDebug) %%printf("ml_monoCtl:initSequence:initSeq=3\n");
		sprintf(seqMsg1, "ml_mono Control Ready");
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
		if (ml_monoCtlDebug) %%printf("ml_monoCtl:waitForCmndEnter:initSeqDone\n");
		efClear(ml_monoMoving_mon);
	} state waitForCmndReady

	when (!initSeqDone) {
	} state initSequence
}

/* The opAck arm comes here, as it needs no delay. */
state waitForCmndReady {
	when () {
		thetaMotRdbkEcho = thetaMotRdbk;
		pvPut(thetaMotRdbkEcho);
		theta2MotRdbkEcho = theta2MotRdbk;
		pvPut(theta2MotRdbkEcho);
		zMotRdbkEcho = zMotRdbk;
		pvPut(zMotRdbkEcho);
		yOffset = yMotRdbk;
		yMotRdbkEcho = yMotRdbk;
		pvPut(yMotRdbkEcho);
		thetaMotVelEcho = thSpeed;
		pvPut(thetaMotVelEcho);
		theta2MotVelEcho = th2Speed;
		pvPut(theta2MotVelEcho);
		zMotVelEcho = zSpeed;
		pvPut(zMotVelEcho);
		thetaMotCmdEcho = thetaMotCmdMon;
		pvPut(thetaMotCmdEcho);
		theta2MotCmdEcho = theta2MotCmdMon;
		pvPut(theta2MotCmdEcho);
		zMotCmdEcho = zMotCmdMon;
		pvPut(zMotCmdEcho);
		thetaDmovEcho = thetaDmov;
		pvPut(thetaDmovEcho);
		theta2DmovEcho = theta2Dmov;
		pvPut(theta2DmovEcho);
		zDmovEcho = zDmov;
		pvPut(zDmovEcho);
		if (IN_AUTO || useSetMode) {
			thetaRdbk = thetaMotRdbk;
			pvPut(thetaRdbk);
			lambdaRdbk = TwoD*sin(thetaRdbk/radConv);
			pvPut(lambdaRdbk);
			ERdbk = hc/lambdaRdbk;
			pvPut(ERdbk);
		}
		ANSWER(ACK_BUTTON, opAck);
		if (ml_monoCtlDebug) {
			%%printf("ml_monoCtl:waitForCmndEnter: ml_monoMoving=%d; ml_monoDone=%d\n",
			%%	ml_monoMoving, ml_monoDone);
		}
		READY_FOR_REQUESTS;
		if (MOVING_ENDS) {
			if (ml_monoCtlDebug) %%printf("ml_monoCtl:waitForCmndEnter: asserting 'done'.\n");
			ml_monoMoving=0;
			pvPut(ml_monoMoving);
		}
	} state waitForCmnd  
}

state waitForCmnd {
	option -t;	/* hearing something does not start the delay anew */
	when (STOPS_TOLD) {
	} state waitForCmndReady

	when (LATTICE_TYPED) {
		if (ml_monoCtlDebug) %%printf("ml_monoCtl:waitForCmnd:Order/D_mon\n");
		sprintf(seqMsg1, "Layer Spacing Changed");
		pvPut(seqMsg1);
		sprintf(seqMsg2, " ");
		pvPut(seqMsg2);
		USE_LATTICE;
	} state dInputChanged

	when (LIMITS_TYPED) {
		if (ml_monoCtlDebug) %%printf("ml_monoCtl:waitForCmnd:thetaMotXxLim_mon\n");
		sprintf(seqMsg1, "Theta Motor Soft Limits Changed");
		pvPut(seqMsg1);
		sprintf(seqMsg2, " ");
		pvPut(seqMsg2);
		USE_LIMITS;
	} state thetaLimits

	when (LIMITS2_TYPED) {
		if (ml_monoCtlDebug) %%printf("ml_monoCtl:waitForCmnd:theta2MotXxLim_mon\n");
		sprintf(seqMsg1, "Theta2 Motor Soft Limits Changed");
		pvPut(seqMsg1);
		sprintf(seqMsg2, " ");
		pvPut(seqMsg2);
		USE_LIMITS2;
	} state thetaLimits

	when (RDBK_TOLD) {
		USE_RDBK;
		if (ml_monoCtlDebug) %%printf("ml_monoCtl:waitForCmnd:thetaMotRdbk_mon\n");
		thetaMotRdbkEcho = thetaMotRdbk;
		pvPut(thetaMotRdbkEcho);
		/*efSet(thetaMotRdbkPseudo_mon);*/
	} state updateRdbk

	when (RDBK2_TOLD) {
		USE_RDBK2;
		if (ml_monoCtlDebug) %%printf("ml_monoCtl:waitForCmnd:theta2MotRdbk_mon\n");
		theta2MotRdbkEcho = theta2MotRdbk;
		pvPut(theta2MotRdbkEcho);
		/*efSet(theta2MotRdbkPseudo_mon);*/
	} state updateRdbk

	when (asked || SETPOINTS_TOLD) {
		LOOK;
	} state request

	when (CUT && OURS_HERE && delay(.1)) {
		LINE_BACK;
	} state waitForCmndReady

	/* A setpoint processed, or put as it is shown, raises Moving too. It sends
	 * no motor: after a stop that would be a start by itself.
	 * C defect: had no arm for it, and stayed Busy until the next move. */
	when (efTestAndClear(ml_monoMoving_mon) && ml_monoMoving) {
		if (ml_monoCtlDebug) %%printf("ml_monoCtl:waitForCmnd:ml_monoMoving_mon\n");
	} state waitForCmndReady

	when (UNSEEN) {
		LOOK;
	} state waitForCmnd

	when (sped && !causedMove && delay(1.)) {
		SPEEDS_BACK;
	} state waitForCmndReady

	when (PUT_PRESSED && delay(.1)) {
		if (ml_monoCtlDebug) %%printf("ml_monoCtl:waitForCmnd:putVals\n");
	} state calcSpeeds

	when (TWEAKED) {
		if (ml_monoCtlDebug) %%printf("ml_monoCtl:waitForCmnd:Tweak\n");
		button = TWEAKS_AFTER(NO_PUT, 0);
	} state tweak

	when (OFFSET_TYPED && !initSeqDone) {
		USE_OFFSET;
	} state waitForCmnd

	when (OFFSET_TYPED) {
		USE_OFFSET;
		if (ml_monoCtlDebug) %%printf("ml_monoCtl:waitForCmnd:yOffset_mon\n");
	} state offsetChanged

	when (MOTORS_DONE && lsSeen != LS_CLOSED) {
		lsSeen = LS_CLOSED;
	} state waitForCmnd

	when (STANDS(ACK_BUTTON, opAck)) {
		if (ml_monoCtlDebug) %%printf("ml_monoCtl:waitForCmnd:opAck\n");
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
		if (ml_monoCtlDebug) %%printf("ml_monoCtl:waitForCmnd:E_mon\n");
		OPEN(E);
	} state eChanged

	when (asked == ASKED_LAMBDA) {
		if (ml_monoCtlDebug) %%printf("ml_monoCtl:waitForCmnd:lambda_mon\n");
		OPEN(lambda);
	} state lChanged

	when (asked == ASKED_THETA) {
		if (ml_monoCtlDebug) %%printf("ml_monoCtl:waitForCmnd:theta_mon\n");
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
		if (ml_monoCtlDebug) %%printf("ml_monoCtl:tweak:E+\n");
		temp = E + ETweakVal * (button == E_INC ? 1 : -1);
		REQUESTS;
		if ((temp>=ELo) && (temp<=EHi)) {
			GIVE(ASKED_E, E, temp);
			ml_monoDone = 0;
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
		if (ml_monoCtlDebug) %%printf("ml_monoCtl:tweak:L\n");
		temp = lambda + LTweakVal * (button == L_INC ? 1 : -1);
		REQUESTS;
		if ((temp>=lambdaLo) && (temp<=lambdaHi)) {
			GIVE(ASKED_LAMBDA, lambda, temp);
			ml_monoDone = 0;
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
		if (ml_monoCtlDebug) %%printf("ml_monoCtl:tweak:th\n");
		temp = theta + thTweakVal * (button == TH_INC ? 1 : -1);
		REQUESTS;
		if ((temp>=thetaLo) && (temp<=thetaHi)) {
			GIVE(ASKED_THETA, theta, temp);
			ml_monoDone = 0;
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
		if (ml_monoCtlDebug) %%printf("ml_monoCtl:dInputChanged\n");
		TO_MANUAL;
		sprintf(seqMsg2, "Set to Manual Mode");
		pvPut(seqMsg2);
		TwoD = ml_monoCtl_calc2dSpacing();
		pvPut(seqMsg1);
		lambdaHi = TwoD*sin(thetaHi/radConv);
		pvPut(lambdaHi);
		lambdaLo = TwoD*sin(thetaLo/radConv);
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
		if (ml_monoCtlDebug) %%printf("ml_monoCtl:thetaLimits\n");
		thetaHi = thetaMotHiLim;
		thetaLo = thetaMotLoLim;
		/* C defect: read theta's limits only, and drove theta where theta2
		 * cannot follow. */
		if (theta2MotHiLim != theta2MotLoLim) {
			if (theta2MotHiLim < thetaHi) thetaHi = theta2MotHiLim;
			if (theta2MotLoLim > thetaLo) thetaLo = theta2MotLoLim;
		}
		if (thetaHi > 89.0) {
			thetaHi = 89.0;
			sprintf(seqMsg2, "ThetaHiLim > 89 deg. (Using 89 deg.)");
			pvPut(seqMsg2);
		}
		if (thetaLo < 0.1) {
			thetaLo = 0.1;
			sprintf(seqMsg2, "ThetaLoLim < 0.1 deg. (Using 0.1 deg.)");
			pvPut(seqMsg2);
		}
		pvPut(thetaHi);
		pvPut(thetaLo);
		lambdaHi = TwoD*sin(thetaHi/radConv);
		pvPut(lambdaHi);
		lambdaLo = TwoD*sin(thetaLo/radConv);
		pvPut(lambdaLo);
		EHi = hc/lambdaLo;
		pvPut(EHi);
		ELo = hc/lambdaHi;
		pvPut(ELo);
		if (OUTSIDE(theta, thetaLo, thetaHi)) {
			theta = CLAMPED(theta, thetaLo, thetaHi);
			TARGETS;
			pvPut(thetaMotDesired);
			pvPut(theta2MotDesired);
			pvPut(zMotDesired);
			REQUESTS;
			ANGLES;
		}
	} state checkDone
}

state eChanged {
	when () { 
		if (ml_monoCtlDebug) %%printf("ml_monoCtl:eChanged\n");
		REQUESTS;
		GIVE(ASKED_LAMBDA, lambda, hc/E);
	} state lChanged
}

state lChanged {
	when (lambda > TwoD) {
		if (ml_monoCtlDebug) %%printf("ml_monoCtl:lChanged: lambda>2*D\n");
		/* Don't change Theta, notify operator */
		sprintf(seqMsg1, "Wavelength > 2d spacing.");
		pvPut(seqMsg1);
		opAlert = 1;
		pvPut(opAlert);
	} state thChanged 

	when () {
		if (ml_monoCtlDebug) %%printf("ml_monoCtl:lChanged\n");
		REQUESTS;
		GIVE(ASKED_THETA, theta, radConv * asin(lambda/TwoD));
	} state thChanged
}

state thChanged {
	when () {
		if (ml_monoCtlDebug) %%printf("ml_monoCtl:thChanged\n");
		REQUESTS;
		if ((theta <= thetaLo) || (theta >= thetaHi)) {
			sprintf(seqMsg1, "Theta constrained to LIMIT");
			pvPut(seqMsg1);
			opAlert = 1;
			pvPut(opAlert);
			TO_MANUAL;
			sprintf(seqMsg2, "Set to Manual Mode");
			pvPut(seqMsg2);
		}
		ANGLES;

		/* Update the readback values as well */
		thetaRdbk = thetaMotRdbk;
		lambdaRdbk = TwoD * sin(thetaRdbk/radConv);
		ERdbk = hc/lambdaRdbk;
		pvPut(thetaRdbk);
		pvPut(lambdaRdbk);
		pvPut(ERdbk);
	} state calcMovements
}

state calcMovements {
	when () {
		if (ml_monoCtlDebug) %%printf("ml_monoCtl:calcMovements\n");

		/* Calculate new Z, check against limits */
		TARGETS;
		if (ccMode != MODE_FREEZE_Z &&
		   ((zMotDesired < zMotLoLim)||(zMotDesired > zMotHiLim))) {
			sprintf(seqMsg1, "Z will exceed soft limits");
			pvPut(seqMsg1);
			sprintf(seqMsg2, "Setting to Manual Mode");
			pvPut(seqMsg2);
			opAlert = 1;
			pvPut(opAlert);
			TO_MANUAL;
		}
		pvPut(thetaMotDesired);
		pvPut(theta2MotDesired);
		pvPut(zMotDesired);
	} state calcSpeeds
}

/* C defect: Put drove with the speeds computed when the value was typed, also
 * after a motor or its speed had changed. */
state calcSpeeds {
	when () {
		/* C defect: took the old speeds from thSpeed, th2Speed and zSpeed, whose
		 * monitors can still hold the previous move's speed after its restore,
		 * which this move's restore then put back. */
		SPEEDS_BACK;
		READ_SPEED(LS_THETA, oldThSpeed);
		READ_SPEED(LS_THETA2, oldTh2Speed);
		READ_SPEED(LS_Z, oldZSpeed);
		/* C defect: divided by each motor's speed, which speed control
		 * itself sets to 0 for a motor with no travel. A zero speed gave
		 * an inf time, which made every speed 0, or 0/0, a NaN, which
		 * failed the comparison below and sent theta's speed through a
		 * division by it. A motor with no speed takes zero time. */
		zTime = 0.0;
		if (oldZSpeed > 0) zTime = fabs(zMotDesired-zMotRdbk)/oldZSpeed;
		thTime = 0.0;
		if (oldThSpeed > 0) thTime = fabs(theta-thetaMotRdbk)/oldThSpeed;
		th2Time = 0.0;
		if (oldTh2Speed > 0) th2Time = fabs(theta-theta2MotRdbk)/oldTh2Speed;
		/* Frozen motors take zero time to move. (tmm) */
		if (ccMode == MODE_FREEZE_Z) {
			/* channel-cut mode: Z frozen */
			zTime = 0.0;
		}
		/*** Test for longest time ***/
		moveTime = thTime;
		if (th2Time > moveTime) moveTime = th2Time;
		if (zTime > moveTime) moveTime = zTime;
		/* The slowest motor keeps its speed, and the others arrive with it.
		 * C defect: theta2 was given theta's speed, whatever its own. */
		newThSpeed = oldThSpeed;
		newTh2Speed = oldTh2Speed;
		newZSpeed = oldZSpeed;
		if (thTime < moveTime) newThSpeed = fabs(theta-thetaMotRdbk)/moveTime;
		if (th2Time < moveTime) newTh2Speed = fabs(theta-theta2MotRdbk)/moveTime;
		if (zTime < moveTime) newZSpeed = fabs(zMotDesired-zMotRdbk)/moveTime;

	} state move_ml_mono
}

state move_ml_mono {
	entry {
		LOOK_FOR_PUT;
		LOOK_FOR_STOP;
	}
	when (IS_HELD && putPass == NO_PUT) {
		ml_monoDone = 1;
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
		if (ml_monoCtlDebug) %%printf("ml_monoCtl:move_ml_mono:auto|put\n");
		if (!sped && oldThSpeed >= 0 && oldTh2Speed >= 0 && oldZSpeed >= 0) {
			SPEED(LS_THETA, thSpeedCmd, newThSpeed);
			SPEED(LS_THETA2, th2SpeedCmd, newTh2Speed);
			if (ccMode == MODE_NORMAL) {
				SPEED(LS_Z, zSpeedCmd, newZSpeed);
			}
		}
		MOVE_BEGINS;
		if (!useSetMode) {
			WITHIN(thetaMotDesired, thetaMotHiLim, thetaMotLoLim, "Theta will exceed soft limits");
			WITHIN(theta2MotDesired, theta2MotHiLim, theta2MotLoLim, "Theta2 will exceed soft limits");
			if (ccMode == MODE_NORMAL) {
				WITHIN(zMotDesired, zMotHiLim, zMotLoLim, "Z will exceed soft limits");
			}
		}
		DRIVE(LS_THETA, thetaMotCmd, thetaMotDesired, thetaMotCmdMon, thetaMotWas, thetaRests, thetaMotRested, pvPut(thetaMotCmd));
		DRIVE(LS_THETA2, theta2MotCmd, theta2MotDesired, theta2MotCmdMon, theta2MotWas, theta2Rests, theta2MotRested, pvPut(theta2MotCmd));
		if (ccMode == MODE_NORMAL) {
			DRIVE(LS_Z, zMotCmd, zMotDesired, zMotCmdMon, zMotWas, zRests, zMotRested, pvPut(zMotCmd));
		}
		TAKE_PUT;
		LOOK_FOR_LOST(MOTORS_LOST);
		HEAR_STOPS;
		if (refused) {
			RECALL(LS_THETA, thetaMotStop);
			RECALL(LS_THETA2, theta2MotStop);
			RECALL(LS_Z, zStop);
			MOVE_REFUSED;
		} else if (pressed) {
			TELL_STOPPED;
		}
		ml_monoDone = 0;
		causedMove = 1;
		LS_COMMANDED;
	} state updateRdbk

	when (1) {
		if (ml_monoCtlDebug) %%printf("ml_monoCtl:move_ml_mono\n");
		TAKEN_WITH_PUT;
	} state waitForCmndEnter
}

state checkDone {
	when (MOTORS_DONE) {
		if (ml_monoCtlDebug) %%printf("ml_monoCtl:checkDone: done\n");
	} state waitForCmndEnter

	when (!MOTORS_DONE) {
		if (ml_monoCtlDebug) %%printf("ml_monoCtl:checkDone: not done\n");
	} state updateRdbk

}

state updateRdbk {
	when (thetaMotRdbk == 0 || theta2MotRdbk == 0) {
		if (ml_monoCtlDebug) %%printf("ml_monoCtl:updateRdbk:thetaMotRdbk==0\n");
		sprintf(seqMsg1, "Theta Motor Readback is 0 !");
		pvPut(seqMsg1);
		sprintf(seqMsg2, " ");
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

	/* Readback and switch monitors may arrive after *Dmov. */
	when (atRest && MOTORS_DONE && delay(0.01)) {
		if (ml_monoCtlDebug) {
			%%printf("ml_monoCtl:updateRdbk:*Dmov (done=%d,moving=%d)\n",
			%%	ml_monoDone, ml_monoMoving);
		}
		/* C defect: cleared behind the puts, and with it a readback told during them. */
		USE_RDBK;
		USE_RDBK2;
		thetaRdbk = thetaMotRdbk;
		lambdaRdbk = TwoD * sin(thetaRdbk/radConv);
		ERdbk = hc/lambdaRdbk;
		pvPut(thetaRdbk);
		pvPut(lambdaRdbk);
		pvPut(ERdbk);
		ml_monoDone = 1;
		LS_REST;
		efSet(thetaMotRdbkPseudo_mon);
		efSet(theta2MotRdbkPseudo_mon);
		if (ml_monoCtlDebug) %%printf("ml_monoCtl:updateRdbk: done\n");
	} state thetaMotStopped


	when (LS_HIT(LS_THETA) || LS_HIT(LS_THETA2)) {
		if (ml_monoCtlDebug) %%printf("ml_monoCtl:updateRdbk: Th limit switch\n");
		sprintf(seqMsg1, "Theta Motor hit a limit switch!");
		pvPut(seqMsg1);
		opAlert = 1;
		pvPut(opAlert);
		TO_MANUAL;
		sprintf(seqMsg2, "Setting to Manual Mode");
		pvPut(seqMsg2);
	} state stop_ml_mono

	/* Ignore Z limit switches in "channel-cut" mode */
	when ((ccMode != MODE_FREEZE_Z) && LS_HIT(LS_Z)) {
		if (ml_monoCtlDebug) %%printf("ml_monoCtl:updateRdbk: Z limit switch\n");
		sprintf(seqMsg1, "Z Motor hit a limit switch!");
		pvPut(seqMsg1);
		opAlert = 1;
		pvPut(opAlert);
		TO_MANUAL;
		sprintf(seqMsg2, "Setting to Manual Mode");
		pvPut(seqMsg2);
	} state stop_ml_mono

	when (!MOTORS_DONE && STOPS_LOST) {
		STOP_AGAIN(LS_THETA, thetaMotStop, thetaRests);
		STOP_AGAIN(LS_THETA2, theta2MotStop, theta2Rests);
		STOP_AGAIN(LS_Z, zStop, zRests);
	} state stopped_ml_monoWait

	when (!MOTORS_DONE && delay(.1)) {
		if (ml_monoCtlDebug>1) %%printf("ml_monoCtl:updateRdbk:moving\n");
		LS_MOVING;
		thetaRdbk = thetaMotRdbk;
		lambdaRdbk = TwoD * sin(thetaRdbk/radConv);
		ERdbk = hc/lambdaRdbk;
		pvPut(thetaRdbk);
		pvPut(lambdaRdbk);
		pvPut(ERdbk);

		thetaMotRdbkEcho = thetaMotRdbk;
		pvPut(thetaMotRdbkEcho);
		theta2MotRdbkEcho = theta2MotRdbk;
		pvPut(theta2MotRdbkEcho);

	} state updateRdbk
}

state thetaMotStopped {
	when (causedMove) {
		if (ml_monoCtlDebug) {
			%%printf("ml_monoCtl:thetaMotStopped:causedMove (done=%d,moving=%d)\n",
			%%	ml_monoDone, ml_monoMoving);
		}
		SPEEDS_BACK;
		if (!refused && limitStop == NO_LIMIT) {
			LOOK_FOR_LOST(MOTORS_LOST);
			if (refused) {
				MOVE_REFUSED;
			}
		}
		HOLD_REQUESTS(STRAYED(LS_THETA, thetaMotCmd, thetaMotDesired)
			|| STRAYED(LS_THETA2, theta2MotCmd, theta2MotDesired)
			|| STRAYED(LS_Z, zMotCmd, zMotDesired));
		causedMove = 0;
		sent = 0;
	} state waitForCmndEnter

	/* Someone moved the Theta motor directly */
	when (!causedMove) {
		if (ml_monoCtlDebug) {
			%%printf("ml_monoCtl:thetaMotStopped:!causedMove (done=%d,moving=%d)\n",
			%%	ml_monoDone, ml_monoMoving);
		}
		if (initSeqDone) {
			REQUESTS;
			opAlert = 1;
			pvPut(opAlert);
			if (limitStop == NO_LIMIT) {
				sprintf(seqMsg1, "Only Theta Motor Moved");
				pvPut(seqMsg1);
				sprintf(seqMsg2, "Hit MOVE to Adjust Z");
				pvPut(seqMsg2);
			}
			TO_MANUAL;
			HOLD_PUT;
		}
		GIVE(ASKED_THETA, theta, thetaMotRdbk);
		GIVE(ASKED_LAMBDA, lambda, TwoD*sin(theta/radConv));
		GIVE(ASKED_E, E, hc/lambda);
	} state thChanged
}

state chkMotorLimits {
	when () {
		if (ml_monoCtlDebug) %%printf("ml_monoCtl:chkMotorLimits\n");
		opAlert = 0;
		thetaRdbk = thetaMotRdbk;
		lambdaRdbk = TwoD * sin(thetaRdbk/radConv);
		ERdbk = hc/lambdaRdbk;
		pvPut(thetaRdbk);
		pvPut(lambdaRdbk);
		pvPut(ERdbk);

		if (ccMode != MODE_FREEZE_Z) {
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
		if (yMotRdbk == 0) {
			sprintf(seqMsg1, "Y Readback of 0 not reasonable");
			pvPut(seqMsg1);
			opAlert = 1;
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

		if (theta2MotRdbk == 0) {
			sprintf(seqMsg1, "Theta2 Readback of 0 not reasonable");
			pvPut(seqMsg1);
			opAlert = 1;
		}
		if ((theta2MotRdbk<theta2MotLoLim)||(theta2MotRdbk>theta2MotHiLim)) {
			sprintf(seqMsg1, "Theta2 Readback outside Motor Limits");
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
		if (ml_monoCtlDebug) %%printf("ml_monoCtl:chkMotorLimitsExit: OK\n");
		pvPut(opAlert);
		sprintf(seqMsg1, "All motors within limits");
		pvPut(seqMsg1);
	} state waitForCmndEnter

	when (opAlert && STOPS_TOLD) {
		HEAR_STOPS;
	} state chkMotorLimitsExit

	when (opAlert && delay(2.)) {
		if (ml_monoCtlDebug) %%printf("ml_monoCtl:chkMotorLimitsExit: opAlert\n");
		pvPut(opAlert);
		sprintf(seqMsg2, "Modify Motor Positions/Limits");
		pvPut(seqMsg2);          
	} state chkMotorLimits
}

state stop_ml_mono {
	when () {
		if (ml_monoCtlDebug) %%printf("ml_monoCtl:stop_ml_mono\n");
		LS_STOP;
		STOP_MOTOR(LS_THETA, thetaMotStop);
		STOP_MOTOR(LS_THETA2, theta2MotStop);
		STOP_MOTOR(LS_Z, zStop);
	} state stopped_ml_monoWait
}

state stopped_ml_monoWait {
	when(delay(1.)) {
		if (ml_monoCtlDebug) %%printf("ml_monoCtl:stopped_ml_monoWait\n");
	} state updateRdbk
}

} /* end of state set ml_monoCtl  */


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

	when (efTestAndClear(theta2MotRdbkPseudo_mon)) {
		theta2MotRdbkEcho = theta2MotRdbk;
		pvPut(theta2MotRdbkEcho);
	} state update

	when (efTestAndClear(zMotRdbk_mon)) {
		zMotRdbkEcho = zMotRdbk;
		pvPut(zMotRdbkEcho);
	} state update

	when (efTestAndClear(yMotRdbk_mon)) {
		yOffset = yMotRdbk;
		yMotRdbkEcho = yMotRdbk;
		pvPut(yMotRdbkEcho);
	} state update

	when (efTestAndClear(thetaMotVel_mon)) {
		thetaMotVelEcho = thSpeed;
		pvPut(thetaMotVelEcho);
	} state update

	when (efTestAndClear(theta2MotVel_mon)) {
		theta2MotVelEcho = th2Speed;
		pvPut(theta2MotVelEcho);
	} state update

	when (efTestAndClear(zMotVel_mon)) {
		zMotVelEcho = zSpeed;
		pvPut(zMotVelEcho);
	} state update

	when (efTestAndClear(thetaMotCmdMon_mon)) {
		thetaMotCmdEcho = thetaMotCmdMon;
		pvPut(thetaMotCmdEcho);
	} state update

	when (efTestAndClear(theta2MotCmdMon_mon)) {
		theta2MotCmdEcho = theta2MotCmdMon;
		pvPut(theta2MotCmdEcho);
	} state update

	when (efTestAndClear(zMotCmdMon_mon)) {
		zMotCmdEcho = zMotCmdMon;
		pvPut(zMotCmdEcho);
	} state update

	when (efTestAndClear(thetaDmov_mon)) {
		thetaDmovEcho = thetaDmov;
		pvPut(thetaDmovEcho);
	} state update

	when (efTestAndClear(theta2Dmov_mon)) {
		theta2DmovEcho = theta2Dmov;
		pvPut(theta2DmovEcho);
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
		theta2MotSetLast = theta2MotSet;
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

	when (efTestAndClear(theta2MotSet_mon)) {
		theta2MotSetCmd = theta2MotSet; pvGet(theta2MotSetCmd);
		if (theta2MotSetCmd == theta2MotSet) theta2MotSetLast = theta2MotSet;
		mirrorSet = theta2MotSetLast;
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
		if (theta2MotSetLast != mirrorSet) {
			theta2MotSetLast = mirrorSet;
			theta2MotSetCmd = mirrorSet;
			pvPut(theta2MotSetCmd);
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
#define NINT(f) (int)((f)>0 ? (f)+0.5 : (f)-0.5)

double ml_monoCtl_calc2dSpacing()
{

	double result;

	result = (2*D)/Order;

	opAlert = 0;
	if (Order < 1) opAlert = 1;
	if (opAlert) {
		/* C defect: sprintf wrote this unbounded into the 40-byte seqMsg1,
		 * past it for an Order of -1e21 and below. */
		snprintf(seqMsg1, sizeof(seqMsg1), "Order == %f?", Order);
	} else {
		sprintf(seqMsg1, "New effective d spacing");
	}
	return(result);
}


}%
