epicsEnvSet("PREFIX", "mini:")

# ===== Beam current parameters =====
epicsEnvSet("BEAM_OFFSET",    "500.0")
epicsEnvSet("BEAM_AMPLITUDE", "25.0")
epicsEnvSet("BEAM_PERIOD",    "4.0")
epicsEnvSet("BEAM_UPDATE_MS", "100")

# ===== Simulated Motors =====
# simMotorCreate(port, lowLimit, highLimit, [pollMs], [start]), limits and
# start in steps
simMotorCreate("ph_mtr", -100000, 100000, 100)
simMotorCreate("edge_mtr", -100000, 100000, 100)
simMotorCreate("slit_mtr", -100000, 100000, 100)
simMotorCreate("dot_mtrx", -500000, 500000, 100)
simMotorCreate("dot_mtry", -500000, 500000, 100)

# ===== Kohzu DCM (Double Crystal Monochromator) =====
# Y/Z hard travel must cover the +-250 soft limits set below: Z needs
# yOffset/sin(theta) (up to ~180mm over 5-20 keV at yOffset=17.5). With a
# narrower simulated range the motor slams into the simulator's limit switch
# mid-move and kohzuCtl aborts the whole move and drops to Manual mode
# ("Z Motor hit a limit switch!").
# kohzuCtl holds its init on a theta, Y or Z readback of 0, so the axes start
# at theta 15 deg and the Y = -yOffset/cos(theta), Z = yOffset/sin(theta) of
# its default geometry at yOffset 17.5 (MRES 0.001).
simMotorCreate("dcm_theta", -10000, 90000, 100, 15000)
simMotorCreate("dcm_y", -250000, 250000, 100, -18117)
simMotorCreate("dcm_z", -250000, 250000, 100, 67615)

# ===== Simulated HSC-1 Slit Controller =====
simHscCreate("HSC1", 100)

# ===== Simulated Quad BPM =====
simQxbpmCreate("QXBPM1", 0.0, 0.0, 100)

# ===== MovingDot detector parameters =====
epicsEnvSet("DOT_SIZE_X",       "640")
epicsEnvSet("DOT_SIZE_Y",       "480")
epicsEnvSet("DOT_MAX_MEMORY",   "50000000")
epicsEnvSet("DOT_SIGMA_X",      "50.0")
epicsEnvSet("DOT_SIGMA_Y",      "25.0")
epicsEnvSet("DOT_BACKGROUND",   "1000.0")
epicsEnvSet("DOT_N_PER_I_PER_S","200.0")

# Configure all beamline components
miniBeamlineConfig()

# Load motors
dbLoadRecords("$(MOTOR)/ioc/motor.template", "P=$(PREFIX),M=ph:mtr,PORT=ph_mtr")
dbLoadRecords("$(MOTOR)/ioc/motor.template", "P=$(PREFIX),M=edge:mtr,PORT=edge_mtr")
dbLoadRecords("$(MOTOR)/ioc/motor.template", "P=$(PREFIX),M=slit:mtr,PORT=slit_mtr")
dbLoadRecords("$(MOTOR)/ioc/motor.template", "P=$(PREFIX),M=dot:mtrx,PORT=dot_mtrx,VELO=500,ACCL=0.1,HLM=500,LLM=-500")
dbLoadRecords("$(MOTOR)/ioc/motor.template", "P=$(PREFIX),M=dot:mtry,PORT=dot_mtry,VELO=500,ACCL=0.1,HLM=500,LLM=-500")

# Load DCM motors and sequencer database.
# VELO/ACCL are set so coordinated moves (KohzuSpeedCtrl=Enable) complete in
# a few seconds. The Kohzu speed coordination scales every motor's VELO so all
# finish together, pacing the fastest axes to the slowest. Z travels the most
# (zMotDesired = yOffset/sin(theta), up to ~200mm over the 5-20 keV range), so
# at the motor.template default VELO it dominates the coordinated time and drags
# Theta down to a crawl (~0.04 deg/s) — the move looks frozen. Give Z the
# highest velocity so its travel time, not Theta's, sets a sane move duration.
dbLoadRecords("$(MOTOR)/ioc/motor.template", "P=$(PREFIX),M=dcm:theta,PORT=dcm_theta,VELO=5,ACCL=0.2")
# Y/Z soft limits are widened for the full energy range (5-20 keV needs Z up
# to ~200mm) through motor.template's HLM/LLM macros, which land in DHLM/DLLM
# at dbLoadRecords time. They cannot be dbpf'd here: st.cmd runs before
# iocInit, and dbpf refuses a record whose lock set is not built yet
# (C dbTest.c:408-411, "dbpf only works after iocInit").
dbLoadRecords("$(MOTOR)/ioc/motor.template", "P=$(PREFIX),M=dcm:y,PORT=dcm_y,VELO=10,ACCL=0.2,HLM=250,LLM=-250")
dbLoadRecords("$(MOTOR)/ioc/motor.template", "P=$(PREFIX),M=dcm:z,PORT=dcm_z,VELO=50,ACCL=0.2,HLM=250,LLM=-250")
dbLoadRecords("$(OPTICS)/db/kohzuSeq.db", "P=$(PREFIX),M_THETA=dcm:theta,M_Y=dcm:y,M_Z=dcm:z,yOffHi=50,yOffLo=-50")

# Load beam current
dbLoadRecords("$(MINI_BEAMLINE)/db/beam_current.template", "P=$(PREFIX)")

# Random-waveform PVs for bulk-transfer benchmarks
# (mini:wf1..mini:wf10, each a 10000-element f64 waveform)
dbLoadRecords("$(MINI_BEAMLINE)/db/random_waveform.template", "P=$(PREFIX)wf,N=1,NELM=10000")
dbLoadRecords("$(MINI_BEAMLINE)/db/random_waveform.template", "P=$(PREFIX)wf,N=2,NELM=10000")
dbLoadRecords("$(MINI_BEAMLINE)/db/random_waveform.template", "P=$(PREFIX)wf,N=3,NELM=10000")
dbLoadRecords("$(MINI_BEAMLINE)/db/random_waveform.template", "P=$(PREFIX)wf,N=4,NELM=10000")
dbLoadRecords("$(MINI_BEAMLINE)/db/random_waveform.template", "P=$(PREFIX)wf,N=5,NELM=10000")
dbLoadRecords("$(MINI_BEAMLINE)/db/random_waveform.template", "P=$(PREFIX)wf,N=6,NELM=10000")
dbLoadRecords("$(MINI_BEAMLINE)/db/random_waveform.template", "P=$(PREFIX)wf,N=7,NELM=10000")
dbLoadRecords("$(MINI_BEAMLINE)/db/random_waveform.template", "P=$(PREFIX)wf,N=8,NELM=10000")
dbLoadRecords("$(MINI_BEAMLINE)/db/random_waveform.template", "P=$(PREFIX)wf,N=9,NELM=10000")
dbLoadRecords("$(MINI_BEAMLINE)/db/random_waveform.template", "P=$(PREFIX)wf,N=10,NELM=10000")

# Load point detectors
dbLoadRecords("$(MINI_BEAMLINE)/db/point_detector.template", "P=$(PREFIX),R=ph:,MTR=ph:mtr,PORT=PD_PH")
dbLoadRecords("$(MINI_BEAMLINE)/db/point_detector.template", "P=$(PREFIX),R=edge:,MTR=edge:mtr,PORT=PD_EDGE")
dbLoadRecords("$(MINI_BEAMLINE)/db/point_detector.template", "P=$(PREFIX),R=slit:,MTR=slit:mtr,PORT=PD_SLIT")

# Load the HSC-1 slit controller and the quad BPM (asyn surface over the
# ports simHscCreate/simQxbpmCreate registered above).
dbLoadRecords("$(MINI_BEAMLINE)/db/hsc.template", "P=$(PREFIX),HSC=hsc1:,PORT=HSC1")
dbLoadRecords("$(MINI_BEAMLINE)/db/qxbpm.template", "P=$(PREFIX)bpm1:,PORT=QXBPM1")

# ===== MovingDot area detector (AD convention: P=detector prefix, R=cam1:) =====
epicsEnvSet("PREFIX", "mini:dot:")
epicsEnvSet("PORT",       "DOT")
epicsEnvSet("QSIZE",      "20")
epicsEnvSet("XSIZE",      "$(DOT_SIZE_X)")
epicsEnvSet("YSIZE",      "$(DOT_SIZE_Y)")
epicsEnvSet("NCHANS",     "2048")
epicsEnvSet("CBUFFS",     "500")
epicsEnvSet("NELEMENTS",  "307200")
epicsEnvSet("FTVL",       "SHORT")
epicsEnvSet("TYPE",       "Int16")
epicsEnvSet("EPICS_DB_INCLUDE_PATH", "$(MINI_BEAMLINE)/db:$(ADCORE)/db")
dbLoadRecords("$(MINI_BEAMLINE)/db/moving_dot.template", "P=$(PREFIX),R=cam1:,IOC=mini:,PORT=DOT")

# Load standard areaDetector plugins for MovingDot
# image1, which commonPlugins.cmd leaves to the st.cmd as C's does
NDStdArraysConfigure("IMAGE1", $(QSIZE), 0, "$(PORT)", 0)
dbLoadRecords("NDStdArrays.template", "P=$(PREFIX),R=image1:,PORT=IMAGE1,NDARRAY_PORT=$(PORT),TYPE=$(TYPE=Int8),FTVL=$(FTVL=UCHAR),NELEMENTS=$(NELEMENTS)")
< $(ADCORE)/iocBoot/commonPlugins.cmd

# Restore top-level prefix
epicsEnvSet("PREFIX", "mini:")

# ===== State machines (spawned here; each runs only after iocInit's PINI pass) =====
seqStart("kohzuCtl", "P=$(PREFIX),M_THETA=dcm:theta,M_Y=dcm:y,M_Z=dcm:z")

# ===== Autosave =====
set_savefile_path("$(MINI_BEAMLINE)/ioc/autosave")
set_requestfile_path("$(MINI_BEAMLINE)/ioc/autosave")
set_requestfile_path("$(MINI_BEAMLINE)/db")
set_requestfile_path("$(ADCORE)/db")
set_pass0_restoreFile("mini_positions.sav")
set_pass0_restoreFile("moving_dot_settings.req", "P=mini:dot:,R=cam1:")
set_pass1_restoreFile("moving_dot_settings.req", "P=mini:dot:,R=cam1:")
create_monitor_set("mini_positions.req", 5)
create_monitor_set("moving_dot_settings.req", 5, "P=mini:dot:,R=cam1:")

iocInit()
