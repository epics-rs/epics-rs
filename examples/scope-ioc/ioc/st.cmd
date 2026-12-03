#============================================================
# st.cmd — Scope Simulator IOC startup script
#
# Port of EPICS testAsynPortDriver IOC.
#
# Usage:
#   cargo run --release -p scope-ioc --features ioc --bin scope-ioc -- ioc/st.cmd
#============================================================

# Environment
epicsEnvSet("PREFIX", "SCOPE:")
epicsEnvSet("PORT",   "scopeSim")

# Create the scope simulator driver
# scopeSimulatorConfig(portName, maxPoints)
scopeSimulatorConfig("$(PORT)", 1000)

# Load the scope database
dbLoadRecords("$(SCOPE_IOC)/db/scopeSimulator.db", "P=$(PREFIX),R=$(PORT):,PORT=$(PORT),ADDR=0,TIMEOUT=1,NPOINTS=1000")
dbLoadRecords("$(ASYN)/db/asynRecord.db", "P=$(PREFIX),R=asyn1,PORT=$(PORT),ADDR=0,OMAX=80,IMAX=80")
asynSetTraceIOMask("$(PORT)",0,0x2)

iocInit()

# After init, the interactive iocsh shell starts.
#
# Example interactive commands:
#   dbl                                         # List all PVs
#   dbpf SCOPE:scopeSim:Run 1                   # Start acquisition
#   dbgf SCOPE:scopeSim:MeanValue_RBV           # Read mean value
#   dbpf SCOPE:scopeSim:NoiseAmplitude 0.2      # Set noise
#   dbpf SCOPE:scopeSim:VertGainSelect 10       # gain 10
#   dbpf SCOPE:scopeSim:Run 0                   # Stop
#   scopeSimulatorReport                        # Show driver status
