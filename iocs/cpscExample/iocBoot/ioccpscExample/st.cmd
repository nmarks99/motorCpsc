# ../../bin/${EPICS_HOST_ARCH}/xeryonExample st.cmd
< envPaths

dbLoadDatabase("../../dbd/ioccpscExampleLinux.dbd")
ioccpscExampleLinux_registerRecordDeviceDriver(pdbbase)

epicsEnvSet("IOCSH_PS1", "$(IOC)>")
epicsEnvSet("PREFIX", "cpscExample:")

# < autosave.iocsh

# Connect to device
epicsEnvSet("CPSC_PORT", "CPSC1")
drvAsynIPPortConfigure("$(CPSC_PORT)_ETH", "164.54.104.173:2000")

#- CpscMotorCreateController(
#-  controller port,
#-  asyn port,
#-  num axes,
#-  moving poll period (ms)
#-  idle poll period (ms)
#- )
CpscMotorCreateController("$(CPSC_PORT)", "$(CPSC_PORT)_ETH", 3, 50, 200)

#- CpscMotorCreateAxis(
#-   controller port,
#-   axis number,
#-   drive slot[1-6],
#-   rsm slot[1-6],
#-   rsm channel[1-3],
#-   scanner slot[1-6],
#-   stage type
#- )
CpscMotorCreateAxis("$(CPSC_PORT)", 0, 1, 4, 1, 1, "CS021-RLS.X")
CpscMotorCreateAxis("$(CPSC_PORT)", 1, 2, 4, 2, 2, "CS021-RLS.Y")
CpscMotorCreateAxis("$(CPSC_PORT)", 2, 3, 4, 3, 5, "CS021-RLS.Z")

# Show debugging messages from the driver
asynSetTraceMask("$(CPSC_PORT)", -1, 0x09)

# Load motor records and extra CPSC databases
dbLoadTemplate("cpsc.substitutions", "P=$(PREFIX),CPSC_PORT=$(CPSC_PORT)")

###############################################################################
iocInit
###############################################################################

# Need NTM=0
dbpf "$(PREFIX)m1.NTM" 0
dbpf "$(PREFIX)m2.NTM" 0
dbpf "$(PREFIX)m3.NTM" 0

# print the time our boot was finished
date
