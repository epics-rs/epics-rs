program hrCtl  ("P=xxx:, N=1, M_PHI1=m9, M_PHI2=m10")

/* SNL compiler options */
option +r;

/* arguments on the command line  :
 * 
 * ex.  seq &hrCtl, "P=xxx:, N=1, M_PHI1=m9, M_PHI2=m10"
 *
 *      P       - prefix     
 *      M_PHI1 - motor record for Theta 1
 *      M_PHI2 - motor record for Theta 2
 */


/*   EDITS & MODIFICATIONS ...
 *
 *
 * 07-16-96 tmm   created, based on kohzuCtl.st
 * 08-19-98 tmm   v2.0 Made reentrant (uglified escaped C code)
 * 08-26-98 tmm   v3.0 use ...Moving busy record. (Database asserts "busy", we
 *                assert "done"; this allows dbPutNotify to detect completion).
 * 02-24-00 tmm   v3.1 Test database's busy flag explicitly.  If someone tells
 *                the monochromator to go to a position it already is at, the
 *                only CA monitor we'll get is the busy flag.
 * 04-09-02 tmm   v3.2 Added Geom variable to select between nested (old) and
 *                symmetric (new) monochromator geometries.  In nested geometry,
 *                first and last xtal surfaces are of (H1,K1,L1), second and
 *                third are of (H2,K2,L2).  In symmetric geometry, first and
 *                second surfaces are (H1,K1,L1), third and fourth are
 *                (H2,K2,L2).
 * 08-05-02 tmm   v3.3 Fixed symmetric geometry.  Fixed phi2 initialization.
 *                Modified transition into "Set" mode so that phi offsets are
 *                automatically recalculated.  "Set" no longer wipes world
 *                offset.
 * 12-15-03 tmm   v3.4 Converted to EPICS 3.14 OSI.
 */

#define MAX(a,b) ((a)>(b)?(a):(b))
#define MIN(a,b) ((a)<(b)?(a):(b))

/* The first to be told again. Nobody can write a name, so an event behind the
 * first one tells of a new connection. */
string  ours;
assign  ours to "{P}HR{N}_phi1PvSI.NAME";
monitor ours;
evflag	lineCut;
sync	ours lineCut;

/* General Purpose PV's used by sequence */
short hrCtlDebug;
assign  hrCtlDebug to "{P}HR{N}CtlDebug"; 
monitor hrCtlDebug;

string  seqMsg1;
assign  seqMsg1 to "{P}HR{N}_SeqMsg1SI"; 

string  seqMsg2;
assign  seqMsg2 to "{P}HR{N}_SeqMsg2SI"; 

short   opAlert;
assign  opAlert to "{P}HR{N}_AlertBO";

short   opAck;
assign  opAck to "{P}HR{N}_OperAckBO";
monitor opAck;

short   putVals; 
assign  putVals to "{P}HR{N}_PutBO";
monitor putVals;
short   putCleared;
assign  putCleared to "{P}HR{N}_PutBO";

short   autoMode;
assign  autoMode to "{P}HR{N}_ModeBO";
monitor autoMode;

short   opMode;
assign  opMode to "{P}HR{N}_Mode2MO";
monitor opMode;
evflag  opMode_mon;
sync    opMode opMode_mon;

short   Geom;
assign  Geom to "{P}HR{N}_GeomMO";
monitor Geom;
evflag  Geom_mon;
sync    Geom Geom_mon;

short   hr_Moving; 
assign  hr_Moving to "{P}HR{N}_Moving";
monitor	hr_Moving;
evflag  hr_Moving_mon;
sync    hr_Moving hr_Moving_mon;
short   movingNow;
assign  movingNow to "{P}HR{N}_Moving";

short	hr_Done;

/* crystal 1 configuration */
double  H1;
assign  H1 to "{P}HR{N}_H1AO";
monitor H1;
evflag  H1_mon;
sync    H1 H1_mon;

double  K1;
assign  K1 to "{P}HR{N}_K1AO";
monitor K1;
evflag  K1_mon;
sync    K1 K1_mon;

double  L1;
assign  L1 to "{P}HR{N}_L1AO";
monitor L1;
evflag  L1_mon;
sync    L1 L1_mon;

double  A1;
assign  A1 to "{P}HR{N}_A1AO";
monitor A1;
evflag  A1_mon;
sync    A1 A1_mon;

double  D1;
assign  D1 to "{P}HR{N}_2d1AO";

/* crystal 2 configuration */
double  H2;
assign  H2 to "{P}HR{N}_H2AO";
monitor H2;
evflag  H2_mon;
sync    H2 H2_mon;

double  K2;
assign  K2 to "{P}HR{N}_K2AO";
monitor K2;
evflag  K2_mon;
sync    K2 K2_mon;

double  L2;
assign  L2 to "{P}HR{N}_L2AO";
monitor L2;
evflag  L2_mon;
sync    L2 L2_mon;

double  A2;
assign  A2 to "{P}HR{N}_A2AO";
monitor A2;
evflag  A2_mon;
sync    A2 A2_mon;

double  D2;
assign  D2 to "{P}HR{N}_2d2AO";

/* E (energy) and Lambda (wavelength) */
/* C defect: monitored E, lambda, theta1, theta2 and worldOff themselves, so a
 * request landing in a pass was computed with in its middle. EReq and the
 * others bring the events, ASK reads the value. */
double  E;
assign  E to "{P}HR{N}_EAO";

double  EReq;
assign  EReq to "{P}HR{N}_EAO";
monitor EReq;
evflag  E_mon;
syncQ    EReq E_mon 100;

double  EHi;
assign  EHi to "{P}HR{N}_EAO.DRVH";

double  ELo;
assign  ELo to "{P}HR{N}_EAO.DRVL";

double  ERdbk;
assign  ERdbk to "{P}HR{N}_ERdbkAO";

double  lambda;
double  lambdaNom;
assign  lambda to "{P}HR{N}_LambdaAO";

double  lambdaReq;
assign  lambdaReq to "{P}HR{N}_LambdaAO";
monitor lambdaReq;
evflag  lambda_mon;
syncQ    lambdaReq lambda_mon 100;

double  lambdaHi;
assign  lambdaHi to "{P}HR{N}_LambdaAO.DRVH";

double  lambdaLo;
assign  lambdaLo to "{P}HR{N}_LambdaAO.DRVL";

double  lambdaRdbk;
assign  lambdaRdbk to "{P}HR{N}_LambdaRdbkAO";

/* theta 1 (angle between beam and crystal planes) */
double  theta1;
assign  theta1 to "{P}HR{N}_Theta1AO";

double  theta1Req;
assign  theta1Req to "{P}HR{N}_Theta1AO";
monitor theta1Req;
evflag  theta1_mon;
syncQ    theta1Req theta1_mon 100;

double  theta1Hi;
assign  theta1Hi to "{P}HR{N}_Theta1AO.DRVH";

double  theta1Lo;
assign  theta1Lo to "{P}HR{N}_Theta1AO.DRVL";

double  theta1Rdbk;
assign  theta1Rdbk to "{P}HR{N}_Theta1RdbkAO";

/* phi 1 (angle between cyrstal planes and horizontal) */
double  phi1;
assign  phi1 to "{P}HR{N}_phi1AO";
monitor phi1;
evflag  phi1_mon;
sync    phi1 phi1_mon;

double  phi1Off;
assign  phi1Off to "{P}HR{N}_phi1OffAO";
monitor phi1Off;
evflag  phi1Off_mon;
sync    phi1Off phi1Off_mon;

double  phi1Hi;
assign  phi1Hi to "{P}HR{N}_phi1AO.DRVH";

double  phi1Lo;
assign  phi1Lo to "{P}HR{N}_phi1AO.DRVL";

double  phi1Rdbk;
assign  phi1Rdbk to "{P}HR{N}_phi1RdbkAO";

/* theta 2 (angle between beam and crystal planes) */
double  theta2;
assign  theta2 to "{P}HR{N}_Theta2AO";

double  theta2Req;
assign  theta2Req to "{P}HR{N}_Theta2AO";
monitor theta2Req;
evflag  theta2_mon;
syncQ    theta2Req theta2_mon 100;

double  theta2Nom;

double  theta2Hi;
assign  theta2Hi to "{P}HR{N}_Theta2AO.DRVH";

double  theta2Lo;
assign  theta2Lo to "{P}HR{N}_Theta2AO.DRVL";

double  theta2Rdbk;
assign  theta2Rdbk to "{P}HR{N}_Theta2RdbkAO";

/* phi 2 (angle between cyrstal planes and horizontal) */
double  phi2;
assign  phi2 to "{P}HR{N}_phi2AO";
monitor phi2;
evflag  phi2_mon;
sync    phi2 phi2_mon;

double  phi2Off;
assign  phi2Off to "{P}HR{N}_phi2OffAO";
monitor phi2Off;
evflag  phi2Off_mon;
sync    phi2Off phi2Off_mon;

double  phi2Hi;
assign  phi2Hi to "{P}HR{N}_phi2AO.DRVH";

double  phi2Lo;
assign  phi2Lo to "{P}HR{N}_phi2AO.DRVL";

double  phi2Rdbk;
assign  phi2Rdbk to "{P}HR{N}_phi2RdbkAO";

/*The following are "soft" PV's that contain motor information that is
  either echoed to or echoed from the actual motor records. The reason
  for these PV's is so the medm display can be independent from the
  motor PV names */

string  phi1MotName;
assign  phi1MotName to "{P}HR{N}_phi1PvSI"; 

string  phi2MotName;
assign  phi2MotName to "{P}HR{N}_phi2PvSI"; 

double  phi1MotCmdEcho;
assign  phi1MotCmdEcho to "{P}HR{N}_phi1CmdAO";

double  phi2MotCmdEcho;
assign  phi2MotCmdEcho to "{P}HR{N}_phi2CmdAO";

double  phi1MotRdbkEcho;
assign  phi1MotRdbkEcho to "{P}HR{N}_phi1RdbkAI";

double  phi2MotRdbkEcho;
assign  phi2MotRdbkEcho to "{P}HR{N}_phi2RdbkAI";

short   phi1DmovEcho;
assign  phi1DmovEcho to "{P}HR{N}_phi1DmovBI";

short   phi2DmovEcho;
assign  phi2DmovEcho to "{P}HR{N}_phi2DmovBI";

/* Confusion may result between the phi* motor variables and the
   user-entered phi*. To eliminate confusion, variables associated
   with the phi* motor are named phi*MotXXXXX, unless it is clear they
   refer to a motor.
*/ 
 
short   phi1MotStop;
assign  phi1MotStop to "{P}{M_PHI1}.STOP";
short   phi1StopTold;
assign  phi1StopTold to "{P}{M_PHI1}.STOP";
monitor phi1StopTold;
evflag  phi1Stop_mon;
syncQ    phi1StopTold phi1Stop_mon 100;

short   phi2MotStop;
assign  phi2MotStop to "{P}{M_PHI2}.STOP";
short   phi2StopTold;
assign  phi2StopTold to "{P}{M_PHI2}.STOP";
monitor phi2StopTold;
evflag  phi2Stop_mon;
syncQ    phi2StopTold phi2Stop_mon 100;

short   phi1Rests;
assign  phi1Rests to "{P}{M_PHI1}.DMOV";

short   phi1Dmov;
assign  phi1Dmov to "{P}{M_PHI1}.DMOV";
monitor phi1Dmov;
evflag  phi1Dmov_mon;
sync    phi1Dmov phi1Dmov_mon;

short   phi2Rests;
assign  phi2Rests to "{P}{M_PHI2}.DMOV";

short   phi2Dmov;
assign  phi2Dmov to "{P}{M_PHI2}.DMOV";
monitor phi2Dmov;
evflag  phi2Dmov_mon;
sync    phi2Dmov phi2Dmov_mon;

/* LIMIT SWITCHES */
short   phi1Hls;
short   phi1Lls;

short   phi2Hls;
short   phi2Lls;


/* Use the following assignments for the real system */
%%  static short  hrCtl_LS_TEST = 0;
assign  phi1Hls to "{P}{M_PHI1}.HLS";
assign  phi1Lls to "{P}{M_PHI1}.LLS";
assign  phi2Hls to "{P}{M_PHI2}.HLS";
assign  phi2Lls to "{P}{M_PHI2}.LLS";

/* Use the following assignment to simulate switches with soft PV's */
/*
%%  static short  hrCtl_LS_TEST = 1;
assign  phi1Hls to "{P}HR{N}_phi1SimHlsBI";
assign  phi1Lls to "{P}HR{N}_phi1SimLlsBI";
assign  phi2Hls to "{P}HR{N}_phi2SimHlsBI";
assign  phi2Lls to "{P}HR{N}_phi2SimLlsBI";
*/

monitor phi1Hls;
monitor phi1Lls;

monitor phi2Hls;
monitor phi2Lls;

/* C defect: monitored the values calcMovements puts here, so moveHR took
 * what the PV held by then: the late echo of an earlier pass's put, or a
 * user's edit landing after the pass assigned them. The move goes where
 * calcMovements put. */
double  phi1MotDesired;
assign  phi1MotDesired to "{P}HR{N}_phi1SetAO";

double  phi2MotDesired;
assign  phi2MotDesired to "{P}HR{N}_phi2SetAO";

double  phi1MotHiLim;
assign  phi1MotHiLim to "{P}{M_PHI1}.HLM";
monitor phi1MotHiLim;
evflag  phi1MotHiLim_mon;
sync    phi1MotHiLim phi1MotHiLim_mon;

double  phi1MotLoLim;
assign  phi1MotLoLim to "{P}{M_PHI1}.LLM";
monitor phi1MotLoLim;
evflag  phi1MotLoLim_mon;
sync    phi1MotLoLim phi1MotLoLim_mon;

double  phi2MotHiLim;
assign  phi2MotHiLim to "{P}{M_PHI2}.HLM";
monitor phi2MotHiLim;
evflag  phi2MotHiLim_mon;
sync    phi2MotHiLim phi2MotHiLim_mon;

double  phi2MotLoLim;
assign  phi2MotLoLim to "{P}{M_PHI2}.LLM";
monitor phi2MotLoLim;
evflag  phi2MotLoLim_mon;
sync    phi2MotLoLim phi2MotLoLim_mon;

double  phi1MotCmd;
assign  phi1MotCmd to "{P}{M_PHI1}";

double  phi2MotCmd;
assign  phi2MotCmd to "{P}{M_PHI2}";

double  phi1MotWas;
double  phi1MotRested;
double  phi1MotCmdMon;
assign  phi1MotCmdMon to "{P}{M_PHI1}";
monitor phi1MotCmdMon;
evflag  phi1MotCmdMon_mon;
sync    phi1MotCmdMon phi1MotCmdMon_mon;

double  phi2MotWas;
double  phi2MotRested;
double  phi2MotCmdMon;
assign  phi2MotCmdMon to "{P}{M_PHI2}";
monitor phi2MotCmdMon;
evflag  phi2MotCmdMon_mon;
sync    phi2MotCmdMon phi2MotCmdMon_mon;

double  phi1MotRdbk;
assign  phi1MotRdbk to "{P}{M_PHI1}.RBV";
monitor phi1MotRdbk;
evflag  phi1MotRdbk_mon;
sync    phi1MotRdbk phi1MotRdbk_mon;
evflag  phi1MotRdbkPseudo_mon;

double  phi2MotRdbk;
assign  phi2MotRdbk to "{P}{M_PHI2}.RBV";
monitor phi2MotRdbk;
evflag  phi2MotRdbk_mon;
sync    phi2MotRdbk phi2MotRdbk_mon;
evflag  phi2MotRdbkPseudo_mon;

/* Support for chasing wandering beam: rotate both crystals by same angle. */
double  worldOff;
assign  worldOff to "{P}HR{N}_worldOffAO";

double  worldOffReq;
assign  worldOffReq to "{P}HR{N}_worldOffAO";
monitor worldOffReq;
evflag  worldOff_mon;
syncQ    worldOffReq worldOff_mon 100;

double  worldTweakVal;
assign  worldTweakVal to "{P}HR{N}_worldTweakAI";
monitor worldTweakVal;

short   worldTweakInc;
assign  worldTweakInc to "{P}HR{N}_worldIncBO";
monitor worldTweakInc;

short   worldTweakDec;
assign  worldTweakDec to "{P}HR{N}_worldDecBO";
monitor worldTweakDec;

/* Set/Use support */
short   useSetMode;
assign  useSetMode to "{P}HR{N}_UseSetBO";
monitor useSetMode;
evflag  useSetMode_mon;
sync    useSetMode useSetMode_mon;

/* tweaking PV's */
double  ETweakVal;
assign  ETweakVal to "{P}HR{N}_ETweakAI";
monitor ETweakVal;

short   ETweakInc;
assign  ETweakInc to "{P}HR{N}_EIncBO";
monitor ETweakInc;

short   ETweakDec;
assign  ETweakDec to "{P}HR{N}_EDecBO";
monitor ETweakDec;

double  LTweakVal;
assign  LTweakVal to "{P}HR{N}_LambdaTweakAI";
monitor LTweakVal;

short   LTweakInc;
assign  LTweakInc to "{P}HR{N}_LambdaIncBO";
monitor LTweakInc;

short   LTweakDec;
assign  LTweakDec to "{P}HR{N}_LambdaDecBO";
monitor LTweakDec;

double  th1TweakVal;
assign  th1TweakVal to "{P}HR{N}_Theta1TweakAI";
monitor th1TweakVal;

short   th1TweakInc;
assign  th1TweakInc to "{P}HR{N}_Theta1IncBO";
monitor th1TweakInc;

short   th1TweakDec;
assign  th1TweakDec to "{P}HR{N}_Theta1DecBO";
monitor th1TweakDec;

double  th2TweakVal;
assign  th2TweakVal to "{P}HR{N}_Theta2TweakAI";
monitor th2TweakVal;

short   th2TweakInc;
assign  th2TweakInc to "{P}HR{N}_Theta2IncBO";
monitor th2TweakInc;

short   th2TweakDec;
assign  th2TweakDec to "{P}HR{N}_Theta2DecBO";
monitor th2TweakDec;

/* min/max theta */
double  thetaMin;
assign  thetaMin to "{P}HR{N}_thetaMin";
monitor thetaMin;
evflag  thetaLim_mon;
sync    thetaMin thetaLim_mon;
double  thetaMax;
assign  thetaMax to "{P}HR{N}_thetaMax";
monitor thetaMax;
sync    thetaMax thetaLim_mon;


%%#include <string.h>
%%#include <math.h>

%%static double hrCtl_calc2dSpacing(struct UserVar *pVar, int xtal, double A, double H, double K, double L);
%%static void hrCtl_calcReadback(struct UserVar *pVar);

short  toggle;
short  causedMove;
short  initSeq;
short  initSeqDone;
double hc;
double PI;
double R2D;
double uR2D;
double D2R;
double D2uR;
double temp;

/* What the motors' soft limits leave of each setpoint. Of the crystals only
 * those that move count. C defect: counted both whatever the mode, set the
 * limits of E and Lambda to 0 on a new lattice, and kept the old ones when
 * the world, the mode, the geometry, thetaMin or thetaMax changed. */
double  theta2HiMot;	/* theta 2 as the motors reach it */
double  theta2LoMot;
#define LIMITS	\
	if (useSetMode) { \
		/* ignore limits entirely during setup */ \
		EHi=0; pvPut(EHi); \
		ELo=0; pvPut(ELo); \
		lambdaHi=0; pvPut(lambdaHi); \
		lambdaLo=0; pvPut(lambdaLo); \
		theta1Hi=0; pvPut(theta1Hi); \
		theta1Lo=0; pvPut(theta1Lo); \
		phi1Hi=0; pvPut(phi1Hi); \
		phi1Lo=0; pvPut(phi1Lo); \
		theta2Hi=0; pvPut(theta2Hi); \
		theta2Lo=0; pvPut(theta2Lo); \
		phi2Hi=0; pvPut(phi2Hi); \
		phi2Lo=0; pvPut(phi2Lo); \
	} else { \
		phi1Hi = phi1MotHiLim * uR2D + (phi1Off + worldOff*uR2D); \
		phi1Lo = phi1MotLoLim * uR2D + (phi1Off + worldOff*uR2D); \
		theta1Hi = MIN(phi1Hi, thetaMax); \
		pvPut(theta1Hi); \
		theta1Lo = MAX(phi1Lo, thetaMin); \
		pvPut(theta1Lo); \
		if (Geom == 0) { \
			/* nested */ \
			phi2Hi = phi2MotHiLim * uR2D + phi2Off + worldOff*uR2D; \
			phi2Lo = phi2MotLoLim * uR2D + phi2Off + worldOff*uR2D; \
			theta2HiMot = phi2Hi - phi1Lo - theta1Lo; \
			theta2LoMot = phi2Lo - phi1Hi - theta1Hi; \
		} else { \
			/* symmetric */ \
			phi2Hi = phi2MotHiLim * uR2D + phi2Off - worldOff*uR2D; \
			phi2Lo = phi2MotLoLim * uR2D + phi2Off - worldOff*uR2D; \
			theta2HiMot = phi2Hi; \
			theta2LoMot = phi2Lo; \
		} \
		theta2Hi = MIN(theta2HiMot, thetaMax); \
		pvPut(theta2Hi); \
		theta2Lo = MAX(theta2LoMot, thetaMin); \
		pvPut(theta2Lo); \
		lambdaHi = D1*sin(theta1Hi*D2R); \
		lambdaLo = D1*sin(theta1Lo*D2R); \
		if (opMode != 0) { \
			lambdaHi = MIN(lambdaHi, D2*sin(theta2Hi*D2R)); \
			lambdaLo = MAX(lambdaLo, D2*sin(theta2Lo*D2R)); \
		} \
		pvPut(lambdaHi); \
		pvPut(lambdaLo); \
		EHi = hc/lambdaLo; \
		pvPut(EHi); \
		ELo = hc/lambdaHi; \
		pvPut(ELo); \
	}
#define MOVING	hr_Moving
#include "monoMove.h"
#define DONE	hr_Done
#define STARTED	initSeqDone
#define ASKED_THETA2	5
#define ASKED_WORLD	6
/* An energy decides the angles of the crystals that move, and in opMode 0 and 2
 * the one angle decides the energy. In opMode 1 an angle does not: crystal 2
 * then still follows the energy that was typed before theta 1. */
#define SETPOINTS	ASK(ASKED_WORLD, worldOff, worldOffReq, worldOff_mon, 0, 0); \
	ASK(ASKED_THETA2, theta2, theta2Req, theta2_mon, theta2Lo, theta2Hi); \
	ASK(ASKED_THETA, theta1, theta1Req, theta1_mon, theta1Lo, theta1Hi); \
	ASK(ASKED_LAMBDA, lambda, lambdaReq, lambda_mon, lambdaLo, lambdaHi); \
	ASK(ASKED_E, E, EReq, E_mon, ELo, EHi); \
	YIELD(ASKED_THETA2, theta2, opMode != 0 && BY_ENERGY(ASKED_THETA2)); \
	YIELD(ASKED_THETA, theta1, opMode != 2 && BY_ENERGY(ASKED_THETA)); \
	YIELD(ASKED_LAMBDA, lambda, BEATS(ASKED_E, ASKED_LAMBDA) || BY_ANGLE(ASKED_LAMBDA)); \
	YIELD(ASKED_E, E, BEATS(ASKED_LAMBDA, ASKED_E) || BY_ANGLE(ASKED_E))
#define BY_ENERGY(WHAT)	(BEATS(ASKED_E, WHAT) || BEATS(ASKED_LAMBDA, WHAT))
#define BY_ANGLE(WHAT)	((opMode == 0 && BEATS(ASKED_THETA, WHAT)) || \
	(opMode == 2 && BEATS(ASKED_THETA2, WHAT)))
#define TAKEN(WHAT, X)	X
#define BACK_TO(WHAT, PREV)	PREV
double	phi1MotHiLimUsed, phi1MotLoLimUsed, phi2MotHiLimUsed, phi2MotLoLimUsed;
#define PHI_LIMITS_TYPED \
	(CHANGED(phi1MotHiLim_mon, phi1MotHiLim, phi1MotHiLimUsed) \
	|| CHANGED(phi1MotLoLim_mon, phi1MotLoLim, phi1MotLoLimUsed) \
	|| CHANGED(phi2MotHiLim_mon, phi2MotHiLim, phi2MotHiLimUsed) \
	|| CHANGED(phi2MotLoLim_mon, phi2MotLoLim, phi2MotLoLimUsed))
#define USE_PHI_LIMITS \
	USE(phi1MotHiLim_mon, phi1MotHiLim, phi1MotHiLimUsed); \
	USE(phi1MotLoLim_mon, phi1MotLoLim, phi1MotLoLimUsed); \
	USE(phi2MotHiLim_mon, phi2MotHiLim, phi2MotHiLimUsed); \
	USE(phi2MotLoLim_mon, phi2MotLoLim, phi2MotLoLimUsed)
double	thetaMinUsed, thetaMaxUsed;
#define THETA_LIM_TYPED \
	(efTest(thetaLim_mon) && !(SAME(thetaMin, thetaMinUsed) && SAME(thetaMax, thetaMaxUsed)))
#define USE_THETA_LIM	USE(thetaLim_mon, thetaMin, thetaMinUsed); thetaMaxUsed = thetaMax
short	setUsed, opModeUsed, geomUsed;
#define SET_TYPED	CHANGED(useSetMode_mon, useSetMode, setUsed)
#define USE_SET	USE(useSetMode_mon, useSetMode, setUsed)
#define OP_MODE_TYPED	CHANGED(opMode_mon, opMode, opModeUsed)
#define USE_OP_MODE	USE(opMode_mon, opMode, opModeUsed)
#define GEOM_TYPED	CHANGED(Geom_mon, Geom, geomUsed)
#define USE_GEOM	USE(Geom_mon, Geom, geomUsed)
#define SHOWN(EACH) \
	EACH(EHi) EACH(ELo) EACH(lambdaHi) EACH(lambdaLo) EACH(theta1Hi) \
	EACH(theta1Lo) EACH(theta2Hi) EACH(theta2Lo) EACH(phi1Hi) EACH(phi1Lo) \
	EACH(phi2Hi) EACH(phi2Lo) EACH(D1) EACH(D2) EACH(phi1) \
	EACH(phi2) EACH(phi1MotDesired) EACH(phi1Rdbk) EACH(theta1Rdbk) EACH(lambdaRdbk) \
	EACH(ERdbk) EACH(phi1MotRdbkEcho) EACH(phi2MotRdbkEcho) EACH(phi1MotCmdEcho) EACH(phi2MotCmdEcho) \
	EACH(phi1DmovEcho) EACH(phi2DmovEcho)
#define ASKED_FOR(EACH) \
	EACH(E) EACH(lambda) EACH(theta1) EACH(theta2) EACH(worldOff) \
	EACH(phi1Off) EACH(phi2Off) EACH(hr_Moving)
#define BUTTONS(EACH) \
	EACH(PUT_BUTTON, putVals) EACH(E_INC, ETweakInc) EACH(E_DEC, ETweakDec) \
	EACH(L_INC, LTweakInc) EACH(L_DEC, LTweakDec) EACH(TH_INC, th1TweakInc) \
	EACH(TH_DEC, th1TweakDec) EACH(TH2_INC, th2TweakInc) EACH(TH2_DEC, th2TweakDec) \
	EACH(WORLD_INC, worldTweakInc) EACH(WORLD_DEC, worldTweakDec)
double	H1Used, K1Used, L1Used, A1Used, H2Used, K2Used, L2Used, A2Used;
#define LATTICE_TYPED \
	(CHANGED(H1_mon, H1, H1Used) || CHANGED(K1_mon, K1, K1Used) \
	|| CHANGED(L1_mon, L1, L1Used) || CHANGED(A1_mon, A1, A1Used) \
	|| CHANGED(H2_mon, H2, H2Used) || CHANGED(K2_mon, K2, K2Used) \
	|| CHANGED(L2_mon, L2, L2Used) || CHANGED(A2_mon, A2, A2Used))
#define USE_LATTICE \
	USE(H1_mon, H1, H1Used); USE(K1_mon, K1, K1Used); \
	USE(L1_mon, L1, L1Used); USE(A1_mon, A1, A1Used); \
	USE(H2_mon, H2, H2Used); USE(K2_mon, K2, K2Used); \
	USE(L2_mon, L2, L2Used); USE(A2_mon, A2, A2Used)
#define SETPOINTS_TOLD	(efTest(E_mon) || efTest(lambda_mon) || efTest(theta1_mon) || efTest(theta2_mon) || efTest(worldOff_mon))
#define TWEAKED	(TWEAKS_AFTER(NO_PUT, 0) != 0)
#define FOR_PHI_LIMITS	1
#define FOR_THETA_LIM	2
#define FOR_PHI_OFF	4
#define FOR_USE_SET	5
#define FOR_OP_MODE	6
#define FOR_GEOM	7
#define TH2_INC	19
#define TH2_DEC	20
#define WORLD_INC	21
#define WORLD_DEC	22
#define TWEAKS_AFTER(PASS, ELSE) \
	E_TWEAKS_AFTER(PASS, \
	FIRST(TH_INC, PRESSED(TH_INC, th1TweakInc), PASS, \
	FIRST(TH_DEC, PRESSED(TH_DEC, th1TweakDec), PASS, \
	FIRST(TH2_INC, PRESSED(TH2_INC, th2TweakInc), PASS, \
	FIRST(TH2_DEC, PRESSED(TH2_DEC, th2TweakDec), PASS, \
	FIRST(WORLD_INC, PRESSED(WORLD_INC, worldTweakInc), PASS, \
	FIRST(WORLD_DEC, PRESSED(WORLD_DEC, worldTweakDec), PASS, ELSE)))))))
double	phi1OffUsed, phi2OffUsed, phi1OffOwn, phi2OffOwn;
#define PHI_OFF_TYPED \
	(CHANGED(phi1Off_mon, phi1Off, phi1OffUsed) || CHANGED(phi2Off_mon, phi2Off, phi2OffUsed))
#define USE_PHI_OFF \
	USE(phi1Off_mon, phi1Off, phi1OffUsed); phi1OffOwn = phi1OffUsed; \
	USE(phi2Off_mon, phi2Off, phi2OffUsed); phi2OffOwn = phi2OffUsed
double	phi1RdbkUsed, phi2RdbkUsed;
#define RDBK_TOLD \
	(CHANGED(phi1MotRdbk_mon, phi1MotRdbk, phi1RdbkUsed) \
	|| CHANGED(phi2MotRdbk_mon, phi2MotRdbk, phi2RdbkUsed))
#define USE_RDBK \
	USE(phi1MotRdbk_mon, phi1MotRdbk, phi1RdbkUsed); \
	USE(phi2MotRdbk_mon, phi2MotRdbk, phi2RdbkUsed)
#define PUT_READBACKS \
	pvPut(phi1Rdbk); \
	pvPut(theta1Rdbk); \
	if (opMode != 0) { \
		pvPut(phi2Rdbk); \
		pvPut(theta2Rdbk); \
	} \
	pvPut(lambdaRdbk); \
	pvPut(ERdbk)
/* Set puts them itself, and the event of the old one would stand for typed. */
#define OFFSET_BACK(VAR, USED, OWN) \
	if (pvGet(VAR) == pvStatOK && SAME(VAR, USED) && !SAME(OWN, USED)) { \
		VAR = OWN; \
		pvPut(VAR); \
	}
#define TYPED_AFTER(PASS) \
	FIRST(FOR_PHI_LIMITS, PHI_LIMITS_TYPED, PASS, \
	FIRST(FOR_THETA_LIM, THETA_LIM_TYPED, PASS, \
	FIRST(FOR_LATTICE, LATTICE_TYPED, PASS, \
	FIRST(FOR_PHI_OFF, PHI_OFF_TYPED, PASS, \
	FIRST(FOR_USE_SET, SET_TYPED, PASS, \
	FIRST(FOR_OP_MODE, OP_MODE_TYPED, PASS, \
	FIRST(FOR_GEOM, GEOM_TYPED, PASS, \
	FIRST(FOR_SETPOINT, asked, PASS, \
	FIRST(FOR_SETPOINT + 1, asked, PASS, \
	FIRST(FOR_SETPOINT + 2, asked, PASS, \
	FIRST(FOR_SETPOINT + 3, asked, PASS, \
	TWEAKS_AFTER(PASS, PUT_NOW))))))))))))
/* An energy, both angles and the world offset may wait beside each other. */
#define FOR_SETPOINTS	(putPass >= FOR_SETPOINT && putPass < E_INC)
/* While Put waits for one kind, waitForCmnd serves no other. */
#define TURN(KIND)	(!PUT_PRESSED || putPass == NO_PUT || putPass == KIND)
/* The motors' angles and the energy that belong to theta 1 and theta 2. */
double	lambdaMade;
#define ANGLES	\
	if ((opMode == 0) || (opMode == 1)) { \
		lambdaMade = D1*sin(theta1*D2R); \
		phi1 = theta1; \
		if (opMode == 1) { \
			if (Geom == 0) { \
				phi2 = phi1 + theta1 + theta2; \
			} else { \
				phi2 = theta2; \
			} \
		} \
	} else { \
		lambdaNom = D1*sin(theta1*D2R); \
		theta2Nom = asin(lambdaNom/D2) * R2D; \
		lambdaMade = D2*sin(theta2*D2R); \
		phi1 = theta1; \
		if (Geom == 0) { \
			phi2 = (phi1 + theta1 + theta2Nom) + R2D * (lambdaMade-lambdaNom) * \
					(1/(D1*cos(theta1*D2R)) + 1/(D2*cos(theta2Nom*D2R))); \
		} else { \
			phi2 = theta2Nom + R2D * (lambdaMade-lambdaNom) * \
					(1/(D1*cos(theta1*D2R)) + 1/(D2*cos(theta2Nom*D2R))); \
		} \
	} \
	pvPut(phi1); \
	if (opMode != 0) { \
		pvPut(phi2); \
	} \
	SHOW(ASKED_LAMBDA, lambda, lambdaMade); \
	SHOW(ASKED_E, E, hc/lambda);

/* LIMITS, and what they draw in. An energy drawn in takes along the angle it is
 * made of, and crystal 2 if it was tuned to crystal 1; a detuned one stays where
 * it is shown. The motors' angles are made anew also when nothing is drawn in,
 * for a new mode or geometry; in Set they would become new offsets. */
short	drawnIn;	/* the energy */
short	tuned;
#define DRAW_IN	\
	LIMITS; \
	drawnIn = OUTSIDE(lambda, lambdaLo, lambdaHi); \
	tuned = (fabs(D1*sin(theta1*D2R) - D2*sin(theta2*D2R)) <= 1e-9*D1); \
	REQUESTS; \
	if (!useSetMode) { \
		if (drawnIn) { \
			if (opMode != 2) theta1 = asin(lambda/D1) * R2D; \
			if (opMode == 2 || (opMode == 1 && tuned)) theta2 = asin(lambda/D2) * R2D; \
			GIVE(ASKED_THETA, theta1, CLAMPED(theta1, theta1Lo, theta1Hi)); \
			GIVE(ASKED_THETA2, theta2, CLAMPED(theta2, theta2Lo, theta2Hi)); \
		} \
		ANGLES; \
	}
#define LS_PHI1	1
#define LS_PHI2	4
/* A put of ours may still be under way, and a second one would be refused.
 * Behind a motion of somebody else the put has no completion, see DRIVE. RESTS
 * is read, as the event of that motion may still be on the way. */
#define PUT_PHI(CMD, RESTS) \
	(pvPutCancel(CMD), RESTS = 0, pvGet(RESTS), RESTS ? pvPut(CMD, ASYNC) : pvPut(CMD))
#define COMPLETE(MOTOR, CMD)	(!(sent & (MOTOR)) || pvPutComplete(CMD))
#define MOTORS_DONE	(AT_REST(LS_PHI1, phi1Dmov) && COMPLETE(LS_PHI1, phi1MotCmd) \
	&& AT_REST(LS_PHI2, phi2Dmov) && COMPLETE(LS_PHI2, phi2MotCmd))
#define STOPS_LOST \
	(STOP_LOST(LS_PHI1, phi1MotStop) || \
	 STOP_LOST(LS_PHI2, phi2MotStop))
#define STOPS_TOLD	(efTest(phi1Stop_mon) || efTest(phi2Stop_mon))
#define HEAR_STOPS \
	HEAR_STOP(LS_PHI1, phi1StopTold, phi1MotStop, phi1MotCmd, phi1MotCmdMon, phi1MotDesired, phi1MotWas, phi1MotRested); \
	HEAR_STOP(LS_PHI2, phi2StopTold, phi2MotStop, phi2MotCmd, phi2MotCmdMon, phi2MotDesired, phi2MotWas, phi2MotRested)
#define LS_CLOSED	(LS_BITS(LS_PHI1, phi1Hls, phi1Lls) | LS_BITS(LS_PHI2, phi2Hls, phi2Lls))
#define READ_MOTORS	READ_MOTOR(LS_PHI1, phi1Rests, phi1MotRdbk, phi1Hls, phi1Lls); \
	READ_MOTOR(LS_PHI2, phi2Rests, phi2MotRdbk, phi2Hls, phi2Lls)
#define LS_AHEAD	(LS_BITS(LS_PHI1, phi1MotDesired > phi1MotRdbk, phi1MotDesired < phi1MotRdbk) \
	| LS_BITS(LS_PHI2, phi2MotDesired > phi2MotRdbk, phi2MotDesired < phi2MotRdbk))

ss hr_Ctl
{
	state init {
		entry {
			if (hrCtlDebug) %%printf("hrCtl:init: entry\n");
		}
		when () {
			initSeq = 0;
		} state initSequence
	}

	state initSequence {
		entry {
			if (hrCtlDebug) %%printf("hrCtl:initSequence: entry\n");
		}
		when (initSeq == 0) {
			hc = 12.3984244;
			PI = 4*atan(1.0);
			R2D = 180/PI;
			uR2D = R2D/1000000;
			D2R = PI/180;
			D2uR = 1000000*PI/180;
			ANSWER(PUT_BUTTON, putVals);
			TO_MANUAL;
			ANSWER(ACK_BUTTON, opAck);
			/* C defect: strcpy and strcat wrote P and M_PHI* unbounded into
			 * the 40-byte names, past them when the two exceed 39 chars. */
			/* C defect: hrCtl_pmacP and hrCtl_pmacM were statics shared by all
			 * instances of this reentrant program; two instances starting at
			 * once could build their names from each other's P. */
			%{
				char *hrCtl_pmacP = seq_macValueGet(ssId,"P");
				char *hrCtl_pmacM = seq_macValueGet(ssId,"M_PHI1");
				if (hrCtl_pmacP == 0 || hrCtl_pmacM == 0) {
					sprintf(pVar->phi1MotName,"??????");
				} else {
					snprintf(pVar->phi1MotName, sizeof(pVar->phi1MotName), "%s%s", hrCtl_pmacP, hrCtl_pmacM);
				}
				hrCtl_pmacM = seq_macValueGet(ssId,"M_PHI2");
				if (hrCtl_pmacP == 0 || hrCtl_pmacM == 0) {
					sprintf(pVar->phi2MotName,"??????");
				} else {
					snprintf(pVar->phi2MotName, sizeof(pVar->phi2MotName), "%s%s", hrCtl_pmacP, hrCtl_pmacM);
				}
			}%
			pvPut(phi1MotName);
			pvPut(phi2MotName);
			USE_LATTICE;
			USE_PHI_OFF;
			USE_SET;
			USE_OP_MODE;
			USE_GEOM;
			USE_THETA_LIM;
			pvGet(E);
			pvGet(lambda);
			pvGet(theta1);
			pvGet(theta2);
			pvGet(worldOff);
			initSeq = 1;
		} state dInputChanged

        when (initSeq == 1) {
			initSeq = 2;
		} state chkMotorLimits

		when (initSeq == 2) {
			initSeq = 3;
			lsSeen = LS_CLOSED;
			limitStop = NO_LIMIT;
			hr_Done = 1;
		} state updateRdbk

		when (initSeq == 3) {
			sprintf(seqMsg1, "HR Control Ready");
			pvPut(seqMsg1);
			%%if (hrCtl_LS_TEST) {
				sprintf(seqMsg2, "LIMIT SWITCH TEST VERSION !!!!");
				pvPut(seqMsg2);
				opAlert = 1;
				pvPut(opAlert);
			%%} else {
				sprintf(seqMsg2, " ");
				pvPut(seqMsg2);
			%%}
			initSeqDone = 1;
			phi1 = phi1MotRdbk * uR2D + (phi1Off + worldOff*uR2D);
			pvPut(phi1);
			theta1 = phi1;
			pvPut(theta1);
			if (Geom == 0) {
				phi2 = phi2MotRdbk * uR2D + phi2Off + worldOff*uR2D;
				theta2 = phi2 - phi1 - theta1;
			} else {
				phi2 = phi2MotRdbk * uR2D + phi2Off - worldOff*uR2D;
				theta2 = phi2;
			}
			if (hrCtlDebug) %%printf("hrCtl:initSequence: opMode=%d, Geom=%d, phi2=%f\n", pVar->opMode, pVar->Geom, pVar->phi2);
			pvPut(phi2);
			pvPut(theta2);
		} state thChanged
	}

	state waitForCmndEnter {
		option -t;	/* hearing something does not start the delay anew */
		entry {
			if (hrCtlDebug) %%printf("hrCtl:waitForCmndEnter: entry\n");
			LOOK;
		}
		when (STOPS_TOLD || UNSEEN) {
			LOOK;
		} state waitForCmndEnter

		when (initSeqDone && delay(.1)) {
			if (hrCtlDebug) %%printf("hrCtl:waitForCmdEnter: initSeqDone\n");
			efClear(hr_Moving_mon);
		} state waitForCmndReady

	    when (!initSeqDone) {
		} state initSequence
	}

	/* The opAck arm comes here, as it needs no delay. */
	state waitForCmndReady {
		when () {
			phi1MotRdbkEcho = phi1MotRdbk;
			pvPut(phi1MotRdbkEcho);
			phi2MotRdbkEcho = phi2MotRdbk;
			pvPut(phi2MotRdbkEcho);

			phi1MotCmdEcho = phi1MotCmdMon;
			pvPut(phi1MotCmdEcho);
			phi1DmovEcho = phi1Dmov;
			pvPut(phi1DmovEcho);

			phi2MotCmdEcho = phi2MotCmdMon;
			pvPut(phi2MotCmdEcho);
			phi2DmovEcho = phi2Dmov;
			pvPut(phi2DmovEcho);

			if (autoMode && 0) {
				/* Calc and put drive values to screen */
				phi1 = phi1MotCmdMon * uR2D + (phi1Off + worldOff*uR2D);
				pvPut(phi1);
				theta1 = phi1;

				if (Geom == 0) {
					phi2 = phi2MotCmdMon * uR2D + phi2Off + worldOff*uR2D;
				} else {
					phi2 = phi2MotCmdMon * uR2D + phi2Off - worldOff*uR2D;
				}
				if (hrCtlDebug) %%printf("hrCtl:waitForCmdEnter: Geom=%d, phi2=%f\n", pVar->Geom, pVar->phi2);
				pvPut(phi2);

				if ((opMode == 0) || (opMode == 1)) {
					lambda = D1*sin(theta1*D2R);
				} else {
					theta2Nom = asin(D1*sin(theta1*D2R)/D2)*R2D;
					lambda = D1*sin(theta1*D2R) +
						D2R * (phi2 - phi1 - theta1 - theta2Nom) /
						( 1/(D1*cos(theta1*D2R)) +
						  1/(D2*cos(theta2Nom*D2R)) );
				}
				pvPut(lambda);
				theta1 = asin(lambda/D1)*R2D;
				pvPut(theta1);
				theta2 = asin(lambda/D2)*R2D;
				pvPut(theta2);
				E = hc/lambda;
				pvPut(E);

				/* Calc and put readback values */
				%%hrCtl_calcReadback(pVar);
				pvPut(phi1Rdbk);
				pvPut(theta1Rdbk);
				pvPut(phi2Rdbk);
				pvPut(theta2Rdbk);
				pvPut(lambdaRdbk);
				pvPut(ERdbk);
			}
			ANSWER(ACK_BUTTON, opAck);
			if (hrCtlDebug) %%printf("hrCtl:waitForCmndEnter: Moving=%d; Done=%d\n", pVar->hr_Moving, pVar->hr_Done);
			READY_FOR_REQUESTS;
			if (MOVING_ENDS) {
				if (hrCtlDebug) %%printf("hrCtl:waitForCmndEnter: asserting 'done'.\n");
				hr_Moving=0;
				pvPut(hr_Moving);
			}
		} state waitForCmnd  
	}

	state waitForCmnd {
		option -t;	/* hearing something does not start the delay anew */
		entry {
			if (hrCtlDebug) %%printf("hrCtl:waitForCmnd: entry\n");
		}
		when (STOPS_TOLD) {
		} state waitForCmndReady

		when (TURN(FOR_PHI_LIMITS) && PHI_LIMITS_TYPED) {
			USE_PHI_LIMITS;
			sprintf(seqMsg1, "Motor Soft Limit Changed");
			pvPut(seqMsg1);
			sprintf(seqMsg2, " ");
			pvPut(seqMsg2);
		} state phiLimits

		when (TURN(FOR_THETA_LIM) && THETA_LIM_TYPED) {
			USE_THETA_LIM;
		} state phiLimits

		when (TURN(FOR_LATTICE) && LATTICE_TYPED) {
			USE_LATTICE;
			sprintf(seqMsg1, "Lattice Spacing Changed");
			pvPut(seqMsg1);
			sprintf(seqMsg2, " ");
			pvPut(seqMsg2);
		} state dInputChanged
 
		when (efTestAndClear(phi1MotRdbkPseudo_mon)) {
			if (hrCtlDebug) %%printf("hrCtl:waitForCmd: phi1MotRdbkPseudo_mon\n");
			efSet(phi1MotRdbkPseudo_mon);
		} state updateRdbk

		when (efTestAndClear(phi2MotRdbkPseudo_mon)) {
			if (hrCtlDebug) %%printf("hrCtl:waitForCmd: phi2MotRdbkPseudo_mon\n");
			efSet(phi2MotRdbkPseudo_mon);
		} state updateRdbk

		when ((TURN(FOR_SETPOINT) || FOR_SETPOINTS) && (asked || SETPOINTS_TOLD)) {
			LOOK;
		} state request

		when (CUT && OURS_HERE && delay(.1)) {
			LINE_BACK;
			if (opMode != 0) {
				pvPut(phi2MotDesired);
				pvPut(phi2Rdbk);
				pvPut(theta2Rdbk);
			}
			OFFSET_BACK(phi1Off, phi1OffUsed, phi1OffOwn);
			OFFSET_BACK(phi2Off, phi2OffUsed, phi2OffOwn);
		} state waitForCmndReady

		when (TURN(FOR_PHI_OFF) && PHI_OFF_TYPED) {
			if (hrCtlDebug) %%printf("hrCtl:waitForCmd: phi*Off_mon\n");
			USE_PHI_OFF;
			/* Calc and put readback values. */
			%%hrCtl_calcReadback(pVar);        
			PUT_READBACKS;
		} state phiLimits

		/* C defect: a motor moved while the program did not see its DMOV stayed
		 * shown where it was. No updateRdbk, which is Manual for a jitter. */
		when (RDBK_TOLD) {
			USE_RDBK;
			phi1MotRdbkEcho = phi1MotRdbk;
			pvPut(phi1MotRdbkEcho);
			phi2MotRdbkEcho = phi2MotRdbk;
			pvPut(phi2MotRdbkEcho);
			%%hrCtl_calcReadback(pVar);
			PUT_READBACKS;
		} state waitForCmnd

		when (UNSEEN) {
			LOOK;
		} state waitForCmnd

		when (PUT_PRESSED && delay(.1)) {
			if (hrCtlDebug) %%printf("hrCtl:waitForCmnd:putVals\n");
		} state calcMovements

		when (TURN(FOR_USE_SET) && SET_TYPED && useSetMode) {
			USE_SET;
			LIMITS;
			/* As the ao clamped it when only one of its limits was 0. */
			pvGet(E);
		} state eChanged

		when (TURN(FOR_USE_SET) && SET_TYPED && !useSetMode) {
			USE_SET;
		} state phiLimits

		when (TURN(FOR_OP_MODE) && OP_MODE_TYPED) {
			USE_OP_MODE;
			if (hrCtlDebug) %%printf("hrCtl:waitForCmnd: opMode event.\n");
			DRAW_IN;
			TO_MANUAL;
			sprintf(seqMsg2, "Set to Manual Mode");
			pvPut(seqMsg2);
		} state calcMovements

		when (TURN(FOR_GEOM) && GEOM_TYPED) {
			USE_GEOM;
			if (hrCtlDebug) %%printf("hrCtl:waitForCmnd: Geom event.\n");
			DRAW_IN;
			TO_MANUAL;
			sprintf(seqMsg1, "New geometry.  Switch Phi 2 motor dir.");
			pvPut(seqMsg1);
			sprintf(seqMsg2, "and recalibrate monochromator.");
			pvPut(seqMsg2);
			opAlert = 1;
			pvPut(opAlert);
		} state calcMovements

		when (TURN(E_INC) && TWEAKED) {
			button = TWEAKS_AFTER(NO_PUT, 0);
		} state tweak

		when (MOTORS_DONE && lsSeen != LS_CLOSED) {
			lsSeen = LS_CLOSED;
		} state waitForCmnd

		when (STANDS(ACK_BUTTON, opAck)) {
			limitStop = NO_LIMIT;
			opAlert = 0;
			pvPut(opAlert);
			sprintf(seqMsg1, " ");
			pvPut(seqMsg1);
			sprintf(seqMsg2, " ");
			pvPut(seqMsg2);
		} state waitForCmndReady

		when (efTestAndClear(hr_Moving_mon)) {
		} state checkAutoMode
		
		when ((!phi1Dmov || !phi2Dmov) && delay(.1)) {
		} state updateRdbk
	}

	state request {
		when (asked == ASKED_E) {
			if (hrCtlDebug) %%printf("hrCtl:waitForCmd: E_mon\n");
			OPEN(E);
		} state eChanged

		when (asked == ASKED_LAMBDA) {
			if (hrCtlDebug) %%printf("hrCtl:waitForCmd: lambda_mon\n");
			OPEN(lambda);
		} state lChanged

		when (asked == ASKED_THETA) {
			if (hrCtlDebug) %%printf("hrCtl:waitForCmd: theta*_mon\n");
			OPEN(theta1);
		} state thChanged

		when (asked == ASKED_THETA2) {
			if (hrCtlDebug) %%printf("hrCtl:waitForCmd: theta*_mon\n");
			OPEN(theta2);
		} state thChanged

		when (asked == ASKED_WORLD) {
			if (hrCtlDebug) %%printf("hrCtl:waitForCmd: worldOff_mon\n");
			TAKE(worldOff);
			DRAW_IN;
		} state calcMovements

		when (asked == ASKED_AGAIN) {
			asked = 0;
		} state thChanged

		when () {
		} state waitForCmnd
	}

	state checkAutoMode {
		entry {
			if (hrCtlDebug) %%printf("hrCtl:checkAutoMode: entry\n");
		}
		/* A setpoint processed, or put as it is shown, raises Moving too. It
		 * sends no motor: after a stop that would be a start by itself.
		 * C defect: in Manual Moving then stayed at 1 until the next Put. */
		when (hr_Moving) {
		} state waitForCmndReady
		when () {
		} state waitForCmnd
	}

	state phiLimits {
		entry {
			if (hrCtlDebug) %%printf("hrCtl:phiLimits: entry\n");
		}
		when () {
			if (hrCtlDebug) %%printf("hrCtl:phiLimits\n");
			DRAW_IN;
			/* C defect: sprintf wrote these %.3f messages unbounded into the
			 * 40-byte seqMsg2, past it for a limit of 1e12 or more, or -1e11
			 * or less. */
			if (!useSetMode) {
				if (phi1Hi > thetaMax) {
					%%snprintf(pVar->seqMsg2, sizeof(pVar->seqMsg2), "Theta1HiLim clipped at %.3f", pVar->thetaMax);
					pvPut(seqMsg2);
				}
				if (phi1Lo < thetaMin) {
					%%snprintf(pVar->seqMsg2, sizeof(pVar->seqMsg2), "Theta1LoLim clipped at %.3f", pVar->thetaMin);
					pvPut(seqMsg2);
				}
				if (theta2HiMot > thetaMax) {
					%%snprintf(pVar->seqMsg2, sizeof(pVar->seqMsg2), "Theta2HiLim clipped at %.3f", pVar->thetaMax);
					pvPut(seqMsg2);
				}
				if (theta2LoMot < thetaMin) {
					%%snprintf(pVar->seqMsg2, sizeof(pVar->seqMsg2), "Theta2LoLim clipped at %.3f", pVar->thetaMin);
					pvPut(seqMsg2);
				}
			}
		} state checkDone /*waitForCmndEnter*/
	}

	state checkDone {
		entry {
			if (hrCtlDebug) %%printf("hrCtl:checkDone: entry\n");
		}
		when (MOTORS_DONE) {
			if (hrCtlDebug) %%printf("hrCtl:checkDone: done\n");
		} state waitForCmndEnter

		when (1) {
			if (hrCtlDebug) %%printf("hrCtl:checkDone: not done\n");
		} state updateRdbk
	}

	state dInputChanged {
		entry {
			if (hrCtlDebug) %%printf("hrCtl:dInputChanged: entry\n");
		}
		when () {
			TO_MANUAL;
			sprintf(seqMsg2, "Set to Manual Mode");
			pvPut(seqMsg2);
			%%pVar->D1 = hrCtl_calc2dSpacing(pVar, 1, pVar->A1, pVar->H1, pVar->K1, pVar->L1);
			pvPut(D1);
			pvPut(seqMsg1);
			%%pVar->D2 = hrCtl_calc2dSpacing(pVar, 2, pVar->A2, pVar->H2, pVar->K2, pVar->L2);
            pvPut(D2);
            pvPut(seqMsg1);

			LIMITS;
			pvPut(opAlert);
			ASK_AGAIN;
		} state request
	}

	state tweak {
		entry {
			if (hrCtlDebug) %%printf("hrCtl:tweak: entry\n");
		}
		when (button == E_INC || button == E_DEC) {
			/* Note ETweakVal is in meV (E is in keV) */
			if (button == E_INC) {
				temp = E + ETweakVal/1000000;
			} else {
				temp = E - ETweakVal/1000000;
			}
			REQUESTS;
			if (useSetMode || ((temp>=ELo) && (temp<=EHi))) {
				GIVE(ASKED_E, E, temp);
				hr_Done = 0;
				sprintf(seqMsg1, "Tweaked E");
				pvPut(seqMsg1);
			} else {
				sprintf(seqMsg1, "Exceeds Limit");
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
			/* Note LTweakVal is in fm (L is in Angstroms) */
			if (button == L_INC) {
				temp = lambda + LTweakVal/100000;
			} else {
				temp = lambda - LTweakVal/100000;
			}
			REQUESTS;
			if (useSetMode || ((temp>=lambdaLo) && (temp<=lambdaHi))) {
				GIVE(ASKED_LAMBDA, lambda, temp);
				hr_Done = 0;
				sprintf(seqMsg1, "Tweaked Lambda");
				pvPut(seqMsg1);
			} else {
				sprintf(seqMsg1, "Exceeds Limit");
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
			if (button == TH_INC) {
				temp = theta1 + th1TweakVal;
			} else {
				temp = theta1 - th1TweakVal;
			}
			REQUESTS;
			if (useSetMode || ((temp>=theta1Lo) && (temp<=theta1Hi))) {
				GIVE(ASKED_THETA, theta1, temp);
				hr_Done = 0;
				sprintf(seqMsg1, "Tweaked Theta 1");
				pvPut(seqMsg1);
			} else {
				sprintf(seqMsg1, "Exceeds Limit");
				pvPut(seqMsg1);
				opAlert = 1;
				pvPut(opAlert);
			}
			if (button == TH_INC) {
				ANSWER(TH_INC, th1TweakInc);
			} else {
				ANSWER(TH_DEC, th1TweakDec);
			}
		} state thChanged

		when (button == TH2_INC || button == TH2_DEC) {
			if (button == TH2_INC) {
				temp = theta2 + th2TweakVal;
			} else {
				temp = theta2 - th2TweakVal;
			}
			REQUESTS;
			if (useSetMode || ((temp>=theta2Lo) && (temp<=theta2Hi))) {
				GIVE(ASKED_THETA2, theta2, temp);
				hr_Done = 0;
				sprintf(seqMsg1, "Tweaked Theta 2");
				pvPut(seqMsg1);
			} else {
				sprintf(seqMsg1, "Exceeds Limit");
				pvPut(seqMsg1);
				opAlert = 1;
				pvPut(opAlert);
			}
			if (button == TH2_INC) {
				ANSWER(TH2_INC, th2TweakInc);
			} else {
				ANSWER(TH2_DEC, th2TweakDec);
			}
		} state thChanged

        when (button == WORLD_INC || button == WORLD_DEC) {
			REQUESTS;
			GIVE(ASKED_WORLD, worldOff, worldOff + worldTweakVal * (button == WORLD_INC ? 1 : -1));
			DRAW_IN;
			sprintf(seqMsg1, "Tweaked world");
			pvPut(seqMsg1);
			if (button == WORLD_INC) {
				ANSWER(WORLD_INC, worldTweakInc);
			} else {
				ANSWER(WORLD_DEC, worldTweakDec);
			}
		} state calcMovements

		when () {
		} state waitForCmnd

    }

	state eChanged {
		entry {
			if (hrCtlDebug) %%printf("hrCtl:eChanged: entry\n");
		}
		when () {                
			if (hrCtlDebug) %%printf("hrCtl:eChanged\n");
			REQUESTS;
			GIVE(ASKED_LAMBDA, lambda, hc/E);
		} state lChanged
	}

	state lChanged {
		entry {
			if (hrCtlDebug) %%printf("hrCtl:lChanged: entry\n");
		}
		when (lambda > D1) {
			/* Don't change Theta, notify operator */
			sprintf(seqMsg1, "Wavelength > 2d spacing of crystal 1.");
			pvPut(seqMsg1);
			opAlert = 1;
			pvPut(opAlert);
		} state thChanged 

		when ((lambda > D2) && (opMode != 0)) {
			/* Don't change Theta, notify operator */
			sprintf(seqMsg1, "Wavelength > 2d spacing of crystal 2.");
			pvPut(seqMsg1);
			opAlert = 1;
			pvPut(opAlert);
		} state thChanged 

		when (opMode == 0) {
			if (hrCtlDebug) %%printf("hrCtl:lChanged, opMode 0\n");
			/* single-crystal mode */
			REQUESTS;
			GIVE(ASKED_THETA, theta1, asin(lambda/D1) * R2D);
		} state thChanged

		when (opMode == 1) {
			if (hrCtlDebug) %%printf("hrCtl:lChanged, opMode 1\n");
			/* two crystals locked together */
			REQUESTS;
			GIVE(ASKED_THETA, theta1, asin(lambda/D1) * R2D);
			GIVE(ASKED_THETA2, theta2, asin(lambda/D2) * R2D);
		} state thChanged

		when (opMode == 2) {
			/* C defect: this branch's debug line said opMode 1. */
			if (hrCtlDebug) %%printf("hrCtl:lChanged, opMode 2\n");
			/*
			 * two crystals: user may change theta 1, but we may not.
			 * We regard theta 1 as defining the nominal energy, and
			 * can move theta 2 to vary energy by a small amount.
			 */
			REQUESTS;
			GIVE(ASKED_THETA2, theta2, asin(lambda/D2) * R2D);
		} state thChanged
	}

	state thChanged {
		entry {
			if (hrCtlDebug) %%printf("hrCtl:thChanged: entry\n");
		}
		when () {
			if (hrCtlDebug) %%printf("hrCtl:thChanged\n");
			REQUESTS;
			if (!useSetMode && ((theta1 <= theta1Lo) || (theta1 >= theta1Hi))) {
				sprintf(seqMsg1, "Theta 1 constrained to LIMIT");
				pvPut(seqMsg1);
				opAlert = 1;
				pvPut(opAlert);
				TO_MANUAL;
				sprintf(seqMsg2, "Set to Manual Mode");
				pvPut(seqMsg2);
			}

			if (!useSetMode && (opMode != 0) && ((theta2 <= theta2Lo) || (theta2 >= theta2Hi))) {
				sprintf(seqMsg1, "Theta 2 constrained to LIMIT");
				pvPut(seqMsg1);
				opAlert = 1;
				pvPut(opAlert);
				TO_MANUAL;
				sprintf(seqMsg2, "Set to Manual Mode");
				pvPut(seqMsg2);
			}

			ANGLES;
			if (opMode == 1) {
				if (hrCtlDebug) %%printf("hrCtl:thChanged: opMode=%d, Geom=%d, theta2=%f\n", pVar->opMode, pVar->Geom, pVar->theta2);
			}
			if (opMode != 0) {
				if (hrCtlDebug) %%printf("hrCtl:thChanged: opMode=%d, Geom=%d, phi2=%f\n", pVar->opMode, pVar->Geom, pVar->phi2);
			}

			/*
			 * Update the readback values as well, since we may have gotten
			 * here because D1 or D2 changed, for example.
			 */
			%%hrCtl_calcReadback(pVar);        
			pvPut(phi1Rdbk);
			pvPut(theta1Rdbk);
			if (opMode != 0) {
				pvPut(phi2Rdbk);
				pvPut(theta2Rdbk);
			}
			pvPut(lambdaRdbk);
			pvPut(ERdbk);
		} state calcMovements
	}

	state calcMovements {
		entry {
			if (hrCtlDebug) %%printf("hrCtl:calcMovements: entry\n");
		}
		when (asked && putPass == NO_PUT) {
		} state request

		when (useSetMode == 0) {
			if (hrCtlDebug) %%printf("hrCtl:calcMovements, USE\n");
			/* Calculate new phi* */
			phi1MotDesired = (phi1 - phi1Off - worldOff*uR2D) * D2uR;
			pvPut(phi1MotDesired);
			if (opMode != 0) {
				if (Geom == 0) {
					phi2MotDesired = (phi2 - phi2Off - worldOff*uR2D) * D2uR;
				} else {
					phi2MotDesired = (phi2 - phi2Off + worldOff*uR2D) * D2uR;
				}
				pvPut(phi2MotDesired);
			}
		} state moveHR

		when (useSetMode == 1) {
			if (hrCtlDebug) %%printf("hrCtl:calcMovements, SET\n");
			/* Calculate new phiOff* */
			/* phi1Off = phi1 - phi1MotRdbk/D2uR - worldOff*uR2D; */
			phi1Off = phi1 - phi1MotRdbk/D2uR;
			phi1OffOwn = phi1Off;
			pvPut(phi1Off);
			if (opMode != 0) {
				/* Don't consider world.  It's not part of calibration
				 * if (Geom == 0) {
				 * 	phi2Off = (phi2 - phi2MotRdbk/D2uR - worldOff*uR2D) * D2uR;
				 * } else {
				 * 	phi2Off = (phi2 - phi2MotRdbk/D2uR + worldOff*uR2D) * D2uR;
				 * }
				 */
				phi2Off = phi2 - phi2MotRdbk/D2uR;
				phi2OffOwn = phi2Off;
				pvPut(phi2Off);
			}
			/* Calculate new phi* */
			phi1MotDesired = (phi1 - phi1Off - worldOff*uR2D) * D2uR;
			pvPut(phi1MotDesired);
			if (opMode != 0) {
				if (Geom == 0) {
					phi2MotDesired = (phi2 - phi2Off - worldOff*uR2D) * D2uR;
				} else {
					phi2MotDesired = (phi2 - phi2Off + worldOff*uR2D) * D2uR;
				}
				pvPut(phi2MotDesired);
			}
			TAKE_PUT;

			/* Calc and put readback values. */
			%%hrCtl_calcReadback(pVar);        
			pvPut(phi1Rdbk);
			pvPut(theta1Rdbk);
			if (opMode != 0) {
				pvPut(phi2Rdbk);
				pvPut(theta2Rdbk);
			}
			pvPut(lambdaRdbk);
			pvPut(ERdbk);
			hr_Done = 1;
		} state waitForCmndEnter
	}

	state moveHR {
		entry {
			if (hrCtlDebug) %%printf("hrCtl:moveHR entry\n");
			LOOK_FOR_PUT;
			LOOK_FOR_STOP;
		}
		when (IS_HELD && putPass == NO_PUT) {
			hr_Done = 1;
		} state waitForCmndEnter

		/* What was typed before Put goes first. */
		when (putPass != NO_PUT && putPass < FOR_SETPOINT) {
		} state waitForCmndReady

		when (FOR_SETPOINTS) {
		} state request

		when (FOR_TWEAK) {
			button = putPass;
		} state tweak

		when (IN_AUTO || putPass == PUT_NOW) {
			if (hrCtlDebug) %%printf("hrCtl:moveHR: putting to motors\n");
			MOVE_BEGINS;
			if (opMode != 0) {
				WITHIN(phi2MotDesired, phi2MotHiLim, phi2MotLoLim, "Phi 2 will exceed soft limits");
			}
			WITHIN(phi1MotDesired, phi1MotHiLim, phi1MotLoLim, "Phi 1 will exceed soft limits");
			if ((opMode == 1) || (opMode == 2)) {
				DRIVE(LS_PHI2, phi2MotCmd, phi2MotDesired, phi2MotCmdMon, phi2MotWas, phi2Rests, phi2MotRested, PUT_PHI(phi2MotCmd, phi2Rests));
			}
			DRIVE(LS_PHI1, phi1MotCmd, phi1MotDesired, phi1MotCmdMon, phi1MotWas, phi1Rests, phi1MotRested, PUT_PHI(phi1MotCmd, phi1Rests));
			TAKE_PUT;
			HEAR_STOPS;
			if (refused) {
				RECALL(LS_PHI1, phi1MotStop);
				RECALL(LS_PHI2, phi2MotStop);
				MOVE_REFUSED;
			} else if (pressed) {
				TELL_STOPPED;
			}
			hr_Done = 0;
			causedMove = 1;
			LS_COMMANDED;
		} state updateRdbk

		when (1) {
			if (hrCtlDebug) %%printf("hrCtl:moveHR: NOT putting to motors\n");
			TAKEN_WITH_PUT;
		} state waitForCmndEnter
	}

	/* C defect: read pvPutComplete in entry only, so a completion landing
	 * once both motors read done woke the state set to a stale "pending",
	 * and Moving stayed Busy for good. */
	state updateRdbk {
		entry {
			if (hrCtlDebug) %%printf("hrCtl:updateRdbk: entry\n");
		}
		when (PRESSED_ON_THE_WAY) {
			HEAR_ON_THE_WAY;
		} state updateRdbk

		when (LS_STARTED) {
			LS_START;
		} state updateRdbk

		when (LS_ENDED) {
			LS_END;
		} state updateRdbk

		/* C defect: phi2's switches ended every motion, also in "Theta1 only". */
		when (LS_HIT(LS_PHI1) || ((opMode != 0) && LS_HIT(LS_PHI2))) {
			if (LS_HIT(LS_PHI1)) {
				sprintf(seqMsg1, "Theta 1 motor hit a limit switch !");
				pvPut(seqMsg1);
			} 
			if ((opMode != 0) && LS_HIT(LS_PHI2)) {
				sprintf(seqMsg1, "Theta 2 motor hit a limit switch !");
				pvPut(seqMsg1);
			} 
			opAlert = 1;
			pvPut(opAlert);
			TO_MANUAL;
			sprintf(seqMsg2, "Setting to Manual Mode");
			pvPut(seqMsg2);
		} state stopHR

		when (!MOTORS_DONE && STOPS_LOST) {
			STOP_AGAIN(LS_PHI1, phi1MotStop, phi1Rests);
			STOP_AGAIN(LS_PHI2, phi2MotStop, phi2Rests);
		} state stoppedHRWait

		when (!phi1Dmov || !phi2Dmov) {
			if (hrCtlDebug) %%printf("hrCtl:updateRdbk: a motor is moving\n");
			LS_MOVING;
			hr_Moving = 1;
			pvPut(hr_Moving);
            
			/* Calc and put readback values. */
			%%hrCtl_calcReadback(pVar);        
			pvPut(phi1Rdbk);
			pvPut(theta1Rdbk);
			if (opMode != 0) {
				pvPut(phi2Rdbk);
				pvPut(theta2Rdbk);
			}
			pvPut(lambdaRdbk);
			pvPut(ERdbk);
		} state updateRdbkAfterDelay

		when (atRest && MOTORS_DONE) {
			if (hrCtlDebug) %%printf("hrCtl:updateRdbk: motors stopped\n");
			USE_RDBK;
			/* Calc and put readback values. */
			%%hrCtl_calcReadback(pVar);        
			pvPut(phi1Rdbk);
			pvPut(theta1Rdbk);
			if (opMode != 0) {
				pvPut(phi2Rdbk);
				pvPut(theta2Rdbk);
			}
			pvPut(lambdaRdbk);
			pvPut(ERdbk);
			/* The setpoints stay when somebody else moved a motor. */
			if (causedMove) {
				hr_Done = 1;
			}
			LS_REST;
		} state motorsStopped
	}

	state updateRdbkAfterDelay {
		when (PRESSED_ON_THE_WAY) {
		} state updateRdbk

		when (delay(.1)) {
		} state updateRdbk
	}

	state motorsStopped {
		entry {
			if (hrCtlDebug) %%printf("hrCtl:motorsStopped: entry\n");
		}
		when (causedMove) {
			if (hrCtlDebug) %%printf("hrCtl:motorsStopped (we started them)\n");
			if (!refused && limitStop == NO_LIMIT) {
				LOOK_FOR_LOST(LOST(LS_PHI1, phi1MotCmd, phi1MotDesired, phi1MotWas)
					| LOST(LS_PHI2, phi2MotCmd, phi2MotDesired, phi2MotWas));
				if (refused) {
					MOVE_REFUSED;
				}
			}
			HOLD_REQUESTS(STRAYED(LS_PHI1, phi1MotCmd, phi1MotDesired)
				|| STRAYED(LS_PHI2, phi2MotCmd, phi2MotDesired));
			causedMove = 0;
			sent = 0;
		}  state waitForCmndEnter

		when (!causedMove) {
			if (hrCtlDebug) %%printf("hrCtl:motorsStopped (we didn't start them)\n");
			/* Some external agent moved one of our motors */
			if (initSeqDone) {
				opAlert = 1;
				pvPut(opAlert);
				if (limitStop == NO_LIMIT) {
					sprintf(seqMsg1, "Somebody moved one of my motors.");
					pvPut(seqMsg1);
				}
				TO_MANUAL;
				HOLD_PUT;
			}
			/* Calc and put readback values. */
			%%hrCtl_calcReadback(pVar);        
			pvPut(phi1Rdbk);
			pvPut(theta1Rdbk);
			if (opMode != 0) {
				pvPut(phi2Rdbk);
				pvPut(theta2Rdbk);
			}
			pvPut(lambdaRdbk);
			pvPut(ERdbk);
		}  state waitForCmndEnter /*thChanged*/
	}

	state chkMotorLimits {
		entry {
			if (hrCtlDebug) %%printf("hrCtl:chkMotorLimits: entry\n");
		}
		when () {
			opAlert = 0;
			/* Calc and put readback values */
			%%hrCtl_calcReadback(pVar);
			pvPut(phi1Rdbk);
			pvPut(theta1Rdbk);
			pvPut(phi2Rdbk);
			pvPut(theta2Rdbk);
			pvPut(lambdaRdbk);
			pvPut(ERdbk);

			if ((phi1MotRdbk<phi1MotLoLim)||(phi1MotRdbk>phi1MotHiLim)) {
				sprintf(seqMsg1, "Theta 1 motor is outside its limits");
				pvPut(seqMsg1);
				opAlert = 1;
			}
			if ((opMode != 0) &&
				((phi2MotRdbk<phi2MotLoLim)||(phi2MotRdbk>phi2MotHiLim))) {
				sprintf(seqMsg1, "Theta 2 motor is outside its limits");
				pvPut(seqMsg1);
				opAlert = 1;
			}
			if (opAlert) {
				pvPut(opAlert);
				TO_MANUAL;
				sprintf(seqMsg2, "Set to manual mode");
				pvPut(seqMsg2);
			}
		} state chkMotorLimitsExit
	}

	state chkMotorLimitsExit {
		option -t;	/* hearing something does not start the delay anew */
		entry {
			if (hrCtlDebug) %%printf("hrCtl:chkMotorLimitsExit: entry\n");
		}
		when (!opAlert) {
			pvPut(opAlert);
			sprintf(seqMsg1, "All motors within limits");
			pvPut(seqMsg1);
		} state waitForCmndEnter

		when (opAlert && STOPS_TOLD) {
			HEAR_STOPS;
		} state chkMotorLimitsExit

		when (opAlert && delay(2.0)) {
			pvPut(opAlert);
			sprintf(seqMsg2, "Modify motor positions and/or limits");
			pvPut(seqMsg2);          
		} state chkMotorLimits
	}

	state stopHR {
		entry {
			if (hrCtlDebug) %%printf("hrCtl:stopHR: entry\n");
		}
		when () {
			LS_STOP;
			STOP_MOTOR(LS_PHI1, phi1MotStop);
			if (opMode != 0) {
				STOP_MOTOR(LS_PHI2, phi2MotStop);
			}
		} state stoppedHRWait
	}

	state stoppedHRWait {
		entry {
			if (hrCtlDebug) %%printf("hrCtl:stoppedHRWait: entry\n");
		}
		when (delay(1.0)) {
		} state updateRdbk
	}

} /* end of state set hr_Ctl  */

/**************************************************************************
 *
 * This State Set keeps the motor independent fields updated 
 *
 **************************************************************************/
ss updatePsuedo
{
	state init {
		entry {
			if (hrCtlDebug) %%printf("hrCtl:updatePsuedo:init: entry\n");
		}
		when () {
			efClear(lineCut);
		} state update
	}

	state update {
		entry {
			if (hrCtlDebug) %%printf("hrCtl:updatePsuedo:update: entry\n");
		}
		when (!efTest(lineCut) && !OURS_HERE) {
			efSet(lineCut);
		} state update

		when (efTestAndClear(phi1MotRdbkPseudo_mon)) {
			phi1MotRdbkEcho = phi1MotRdbk;
			pvPut(phi1MotRdbkEcho);
		} state update

		when (efTestAndClear(phi2MotRdbkPseudo_mon)) {
			phi2MotRdbkEcho = phi2MotRdbk;
			pvPut(phi2MotRdbkEcho);
		} state update

		when (efTestAndClear(phi1MotCmdMon_mon)) {
			phi1MotCmdEcho = phi1MotCmdMon;
			pvPut(phi1MotCmdEcho);
		} state update

		when (efTestAndClear(phi2MotCmdMon_mon)) {
			phi2MotCmdEcho = phi2MotCmdMon;
			pvPut(phi2MotCmdEcho);
		} state update

		when (efTestAndClear(phi1Dmov_mon)) {
			phi1DmovEcho = phi1Dmov;
			pvPut(phi1DmovEcho);
		} state update

		when (efTestAndClear(phi2Dmov_mon)) {
			phi2DmovEcho = phi2Dmov;
			pvPut(phi2DmovEcho);
		} state update
    }

}

/***************************************************************************/
/***************************************************************************/
/*   C subroutines */

%{

static double hrCtl_calc2dSpacing(struct UserVar *pVar, int xtal, double A, double H, double K, double L)
{
	double result;
	float  avg;
	double nint;

	result = (2*A)/sqrt(H*H + K*K + L*L);

	/* determine validity of H, K, L */
	pVar->opAlert = 0;
	if (((fmod(H,2)) != (fmod(K,2))) || ((fmod(H,2)) != (fmod(L,2)))) 
		pVar->opAlert = 1;
	avg = (H+K+L)/2.0;
	/* C defect: nint was NINT(avg), an int cast undefined once |avg|
	 * passes INT_MAX; round() gives the same value below that. */
	nint = round(avg);
	if ((fabs(avg-nint) <= .25) && (fmod(nint,2)))  
		pVar->opAlert = 1;
	if (pVar->opAlert) {
		sprintf(pVar->seqMsg1, "Invalid HKL combination for crystal %1d", xtal);
	}
    return(result);
}

static void hrCtl_calcReadback(struct UserVar *pVar)
{

	pVar->phi1Rdbk = pVar->phi1MotRdbk * pVar->uR2D +
		(pVar->phi1Off + pVar->worldOff*pVar->uR2D);
	pVar->theta1Rdbk = pVar->phi1Rdbk;

	switch (pVar->opMode) {
	case 0:
		pVar->lambdaRdbk = pVar->D1*sin(pVar->theta1Rdbk*pVar->D2R);
		break;

	case 1:
		if (pVar->Geom == 0) {
			pVar->phi2Rdbk = pVar->phi2MotRdbk * pVar->uR2D +
				(pVar->phi2Off + pVar->worldOff*pVar->uR2D);
		} else {
			pVar->phi2Rdbk = pVar->phi2MotRdbk * pVar->uR2D +
				(pVar->phi2Off - pVar->worldOff*pVar->uR2D);
		}
		pVar->lambdaRdbk = pVar->D1*sin(pVar->theta1Rdbk*pVar->D2R);
		break;

	case 2:
		if (pVar->Geom == 0) {
			pVar->phi2Rdbk = pVar->phi2MotRdbk * pVar->uR2D +
				(pVar->phi2Off + pVar->worldOff*pVar->uR2D);
		} else {
			pVar->phi2Rdbk = pVar->phi2MotRdbk * pVar->uR2D +
				(pVar->phi2Off - pVar->worldOff*pVar->uR2D);
		}
		pVar->theta2Nom = asin(pVar->D1*sin(pVar->theta1Rdbk*pVar->D2R)/pVar->D2) * pVar->R2D;
		if (pVar->Geom == 0) {
			pVar->lambdaRdbk = pVar->D1*sin(pVar->theta1Rdbk*pVar->D2R) +
				pVar->D2R * (pVar->phi2Rdbk - pVar->phi1Rdbk - pVar->theta1Rdbk - pVar->theta2Nom) /
				( 1/(pVar->D1*cos(pVar->theta1Rdbk*pVar->D2R)) + 1/(pVar->D2*cos(pVar->theta2Nom*pVar->D2R)) );
		} else {
			pVar->lambdaRdbk = pVar->D1*sin(pVar->theta1Rdbk*pVar->D2R) +
				pVar->D2R * (pVar->phi2Rdbk - pVar->theta2Nom) /
				( 1/(pVar->D1*cos(pVar->theta1Rdbk*pVar->D2R)) + 1/(pVar->D2*cos(pVar->theta2Nom*pVar->D2R)) );
		}
		break;
	}
	pVar->theta1Rdbk = asin(pVar->lambdaRdbk/pVar->D1) * pVar->R2D;
	if (pVar->opMode != 0) pVar->theta2Rdbk = asin(pVar->lambdaRdbk/pVar->D2) * pVar->R2D;
	pVar->ERdbk = pVar->hc/pVar->lambdaRdbk;

	return;
}

}%
