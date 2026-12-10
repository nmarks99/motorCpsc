# ../../bin/${EPICS_HOST_ARCH}/xeryonExample st.cmd
< envPaths

dbLoadDatabase("../../dbd/ioccpscExampleLinux.dbd")
ioccpscExampleLinux_registerRecordDeviceDriver(pdbbase)

epicsEnvSet("IOCSH_PS1", "$(IOC)>")
epicsEnvSet("PREFIX", "cpscExample:")

# Connect to device
epicsEnvSet("CPSC_PORT", "CPSC1")
drvAsynIPPortConfigure("$(CPSC_PORT)_ETH", "164.54.104.173:2000")

# Create controller and axes
CpscMotorCreateController("$(CPSC_PORT)", "$(CPSC_PORT)_ETH", 3, 50, 200)
CpscMotorCreateAxis("$(CPSC_PORT)", 0, "CS021-RLS.X")
CpscMotorCreateAxis("$(CPSC_PORT)", 1, "CS021-RLS.Y")
CpscMotorCreateAxis("$(CPSC_PORT)", 2, "CS021-RLS.Z")

# Load motor records and extra CPSC databases
dbLoadTemplate("cpsc.substitutions", "P=$(PREFIX),CPSC_PORT=$(CPSC_PORT)")

###############################################################################
iocInit
###############################################################################

# print the time our boot was finished
date
