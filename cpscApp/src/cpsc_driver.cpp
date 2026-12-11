#include <algorithm>
#include <cmath>
#include <iterator>
#include <sstream>
#include <string>
#include <vector>
#include <chrono>

#include <asynOctetSyncIO.h>
#include <epicsExport.h>
#include <epicsThread.h>
#include <iocsh.h>

#include "cpsc_driver.hpp"

// Splits a c style string into a vector<double>
std::vector<int> split_char_arr(const char* msg, char delimiter) {
    std::string s_msg(msg);
    std::replace(s_msg.begin(), s_msg.end(), delimiter, ' ');
    std::istringstream ss(s_msg);
    std::vector<int> v_out{std::istream_iterator<double>(ss), {}};
    return v_out;
}

constexpr long DRIVER_RESOLUTION = 1e9;   // controller reports in meters with nanometer precision
constexpr double STEPS_PER_NANOMETER = 1; // TODO: What is this really?
constexpr double LOW_LIMIT = -4802360.0;  // nanometers (for axis 1 only?)
constexpr double HIGH_LIMIT = 4802361.0;  // nanometers (for axis 1 only?)

CpscMotorController::CpscMotorController(const char* portName, const char* CpscMotorPortName, int numAxes,
                                         double movingPollPeriod, double idlePollPeriod)
    : asynMotorController(portName, numAxes, NUM_PARAMS,
                          0, // No additional interfaces beyond the base class
                          0, // No additional callback interfaces beyond those in base class
                          ASYN_CANBLOCK | ASYN_MULTIDEVICE,
                          1,    // autoconnect
                          0, 0) // Default priority and stack size
{
    asynStatus status;
    static const char* functionName = "CpscMotorController::CpscMotorController";

    createParam("CPSC_FREQUENCY", asynParamInt32, &CpscFrequencyIndex_);
    createParam("CPSC_TEMPERATURE", asynParamInt32, &CpscTemperatureIndex_);
    createParam("CPSC_DRIVE_FACTOR", asynParamFloat64, &CpscDriveFactorIndex_);
    createParam("CPSC_STEP_SIZE", asynParamInt32, &CpscStepSizeIndex_);
    createParam("CPSC_MOVING_DEADBAND", asynParamInt32, &CpscMovingDeadbandIndex_);
    createParam("CPSC_FEEDBACK_ENABLE", asynParamInt32, &CpscFeedbackEnableIndex_);
    createParam("CPSC_FEEDBACK_DONE", asynParamInt32, &CpscFeedbackDoneIndex_);

    setIntegerParam(CpscMovingDeadbandIndex_, DEFAULT_MOVING_DEADBAND);
    callParamCallbacks();

    if (numAxes > 3) {
        asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR, "Requested %d axes but 3 will be used", numAxes);
        numAxes = 3;
    }

    status = pasynOctetSyncIO->connect(CpscMotorPortName, 0, &pasynUserController_, NULL);
    if (status) {
        asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR, "%s: cannot connect to CPSC motor controller\n",
                  functionName);
    }
    pasynOctetSyncIO->setInputEos(pasynUserController_, "\r\n", 2);
    pasynOctetSyncIO->setOutputEos(pasynUserController_, "\r\n", 2);

    sprintf(outString_, "/VER");
    writeReadController();
    asynPrint(pasynUserSelf, ASYN_TRACE_ERROR, "Version: %s\n", inString_);

    sprintf(outString_, "/MODLIST");
    writeReadController();
    asynPrint(pasynUserSelf, ASYN_TRACE_ERROR, "Modules: %s\n", inString_);

    // Make sure the controller's feedback is disabled
    sprintf(outString_, "FBXT");
    writeReadController();

    // TODO: ensure moving poll period is fast enough for our control loop
    startPoller(movingPollPeriod, idlePollPeriod, 2);
}

extern "C" int CpscMotorCreateController(const char* portName, const char* CpscMotorPortName, int numAxes,
                                         int movingPollPeriod, int idlePollPeriod) {
    new CpscMotorController(portName, CpscMotorPortName, numAxes, movingPollPeriod / 1000.,
                            idlePollPeriod / 1000.);
    return asynSuccess;
}

void CpscMotorController::report(FILE* fp, int level) {
    // "dbior" from iocsh can be useful to see what's going on here
    fprintf(fp, "CPSC Motor Controller driver %s\n", this->portName);
    fprintf(fp, "    numAxes=%d\n", numAxes_);
    fprintf(fp, "    moving poll period=%f\n", movingPollPeriod_);
    fprintf(fp, "    idle poll period=%f\n", idlePollPeriod_);

    // Call the base class method
    asynMotorController::report(fp, level);
}

CpscMotorAxis* CpscMotorController::getAxis(asynUser* pasynUser) {
    return static_cast<CpscMotorAxis*>(asynMotorController::getAxis(pasynUser));
}

CpscMotorAxis* CpscMotorController::getAxis(int axisNo) {
    return static_cast<CpscMotorAxis*>(asynMotorController::getAxis(axisNo));
}

CpscMotorAxis::CpscMotorAxis(CpscMotorController* pC, int axisNo, const char* stage_name)
    : asynMotorAxis(pC, axisNo), pC_(pC), stage_name_(stage_name) {

    axisIndex_ = axisNo + 1;

    setIntegerParam(pC_->motorStatusHasEncoder_, 1);
    setIntegerParam(pC_->motorStatusGainSupport_, 1);

    callParamCallbacks();
}

void CpscMotorAxis::report(FILE* fp, int level) {
    if (level > 0) {
        fprintf(fp, "  Axis #%d, sensor=%s\n", axisNo_, stage_name_.c_str());
    }
    asynMotorAxis::report(fp, level);
}

asynStatus CpscMotorAxis::stop(double acceleration) {
    sprintf(pC_->outString_, "STP %d", axisIndex_);
    return pC_->writeReadController();
}

asynStatus CpscMotorAxis::move(double position, int relative, double min_velocity, double max_velocity,
                               double acceleration) {

    move_params_.target = position;
    pC_->getIntegerParam(pC_->CpscTemperatureIndex_, &move_params_.temp);
    pC_->getIntegerParam(axisNo_, pC_->CpscFrequencyIndex_, &move_params_.freq);
    pC_->getIntegerParam(axisNo_, pC_->CpscStepSizeIndex_, &move_params_.rss);
    pC_->getDoubleParam(axisNo_, pC_->CpscDriveFactorIndex_, &move_params_.df);

    printf("CpscMotorAxis::move()\n");
    printf("Target(m): %lf\n", move_params_.target);
    printf("Temp: %d\n", move_params_.temp);
    printf("Freq: %d\n", move_params_.freq);
    printf("Step size: %d\n", move_params_.rss);
    printf("Drive factor: %lf\n\n", move_params_.df);

    move_state_ = MoveState::Course;

    return asynSuccess;
}

asynStatus CpscMotorAxis::poll(bool* moving) {
    asynStatus asyn_status = asynSuccess;

    // Read position
    // TODO: don't hardcode 4 here. Get RSM module index as ctor param
    // TODO: could we use PGVA in controller::poll instead? How to get stage names there?
    sprintf(pC_->outString_, "PGV 4 %d %s", axisIndex_, stage_name_.c_str());
    asyn_status = pC_->writeReadController();
    if (asyn_status) {
        asynPrint(pasynUser_, ASYN_TRACE_ERROR, "CpscMotorAxis::poll(): Communication error\n");
        return asyn_status;
    }

    double position_m = std::stod(pC_->inString_);
    long long_position_nm = DRIVER_RESOLUTION * position_m;
    setDoubleParam(pC_->motorPosition_, long_position_nm); // RRBV [nanometers]
    setDoubleParam(pC_->motorEncoderPosition_, long_position_nm);

    int done = 1;
    if (move_state_ == MoveState::Done) {
        // Determine if moving with position delta and configurable deadband
        int moving_deadband = 0;
        pC_->getIntegerParam(axisNo_, pC_->CpscMovingDeadbandIndex_, &moving_deadband);
        if (!first_poll_) {
            double delta = fabs(static_cast<double>(long_position_nm) - last_pos_);
            if (delta > moving_deadband) {
                done = 0;
            }
        }
        last_pos_ = static_cast<double>(long_position_nm);
        first_poll_ = false;
    } else if (move_state_ == MoveState::Course) {

        done = 0;

        // int steps = 100; // TODO: compute this value from PID
        // unsigned int usteps = std::abs(steps);
        // int dir = steps < 0 ? 0 : 1;

        printf("Running[%d]\n", test_count_);
        test_count_++;
        if (test_count_ > 100) {
            test_count_ = 0;
            printf("Done\n");
            move_state_ = MoveState::Done;
            done = 1;
        }

        // MOV [ADDR] [DIR] [FREQ] [RSS] [STEPS] [TEMP] [STAGE] [DF]
        // sprintf(pC_->outString_,
            // "MOV %d %d %d %d %d %d %s %f",
            // axisNo_,
            // dir,
            // move_params_.freq,
            // move_params_.step_size,
            // usteps,
            // move_params_.temperature,
            // stage_name_.c_str(),
            // move_params_.df
        // );

        // int course_threshold = 10000; // TODO: read from asyn param
        // if (std::fabs(position_m - move_params_.target) <= course_threshold) {
            // move_state_ = MoveState::Done;
            // done = 1;
        // }

    } else if (move_state_ == MoveState::Fine){
        done = 0;
        // TODO: implement this later, only if CNEN = 1
    }

    *moving = !done;
    setIntegerParam(pC_->motorStatusDone_, done);
    setIntegerParam(pC_->motorStatusMoving_, !done);

    callParamCallbacks();
    return asyn_status;
}

extern "C" int CpscMotorCreateAxis(const char* ctrl_port, int axis_num, const char* stage_name) {
    CpscMotorController* pC;
    pC = (CpscMotorController*)findAsynPortDriver(ctrl_port);
    if (!pC) {
        printf("CpscMotorCreateAxis: Error: controller %s not found\n", ctrl_port);
        return asynError;
    }
    new CpscMotorAxis(pC, axis_num, stage_name);
    return asynSuccess;
}

// ==================
// iocsh registration
// ==================

// CpscMotorCreateController
static const iocshArg CpscMotorCreateControllerArg0 = {"Controller port name", iocshArgString};
static const iocshArg CpscMotorCreateControllerArg1 = {"drvAsynIPPort name", iocshArgString};
static const iocshArg CpscMotorCreateControllerArg2 = {"Number of axes", iocshArgInt};
static const iocshArg CpscMotorCreateControllerArg3 = {"Moving poll period (ms)", iocshArgInt};
static const iocshArg CpscMotorCreateControllerArg4 = {"Idle poll period (ms)", iocshArgInt};
static const iocshArg* const CpscMotorCreateControllerArgs[] = {
    &CpscMotorCreateControllerArg0, &CpscMotorCreateControllerArg1, &CpscMotorCreateControllerArg2,
    &CpscMotorCreateControllerArg3, &CpscMotorCreateControllerArg4};
static const iocshFuncDef CpscMotorCreateControllerDef = {"CpscMotorCreateController", 5,
                                                          CpscMotorCreateControllerArgs};

static void CpscMotorCreateControllerCallFunc(const iocshArgBuf* args) {
    CpscMotorCreateController(args[0].sval, args[1].sval, args[2].ival, args[3].ival, args[4].ival);
}

// CpscMotorCreateAxis
static const iocshArg CpscMotorCreateAxisArg0 = {"Controller port name", iocshArgString};
static const iocshArg CpscMotorCreateAxisArg1 = {"Axis number", iocshArgInt};
static const iocshArg CpscMotorCreateAxisArg2 = {"Sensor name", iocshArgString};
static const iocshArg* const CpscMotorCreateAxisArgs[] = {&CpscMotorCreateAxisArg0, &CpscMotorCreateAxisArg1,
                                                          &CpscMotorCreateAxisArg2};
static const iocshFuncDef CpscMotorCreateAxisDef = {"CpscMotorCreateAxis", 3, CpscMotorCreateAxisArgs};

static void CpscMotorCreateAxisCallFunc(const iocshArgBuf* args) {
    CpscMotorCreateAxis(args[0].sval, args[1].ival, args[2].sval);
}

static void CpscMotorRegister(void) {
    iocshRegister(&CpscMotorCreateControllerDef, CpscMotorCreateControllerCallFunc);
    iocshRegister(&CpscMotorCreateAxisDef, CpscMotorCreateAxisCallFunc);
}

extern "C" {
epicsExportRegistrar(CpscMotorRegister);
}
