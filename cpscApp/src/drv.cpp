#include <algorithm>
#include <cmath>
#include <iterator>
#include <sstream>
#include <string>
#include <vector>
#include <array>
#include <charconv>
#include <optional>

#include <asynOctetSyncIO.h>
#include <epicsExport.h>
#include <epicsThread.h>
#include <iocsh.h>

#include "drv.hpp"

// Splits a c style string into a vector<double>
std::vector<int> split_char_arr(const char* msg, char delimiter) {
    std::string s_msg(msg);
    std::replace(s_msg.begin(), s_msg.end(), delimiter, ' ');
    std::istringstream ss(s_msg);
    std::vector<int> v_out{std::istream_iterator<double>(ss), {}};
    return v_out;
}

constexpr long DRIVER_RESOLUTION = 1e9;   // controller reports in meters with nanometer precision
// constexpr double STEPS_PER_NANOMETER = 1; // ???
// constexpr double LOW_LIMIT = -4802360.0;  // nanometers (for axis 1 only?)
// constexpr double HIGH_LIMIT = 4802361.0;  // nanometers (for axis 1 only?)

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

    createParam("FREQUENCY", asynParamInt32, &frequencyId_);
    createParam("TEMPERATURE", asynParamInt32, &temperatureId_);
    createParam("DRIVE_FACTOR", asynParamFloat64, &driveFactorId_);
    createParam("STEP_SIZE", asynParamInt32, &stepSizeId_);
    createParam("MOVING_DEADBAND", asynParamInt32, &movingDeadbandId_);
    createParam("COURSE_THRESH", asynParamInt32, &courseThreshId_);
    createParam("FINE_THRESH", asynParamInt32, &fineThreshId_);

    setIntegerParam(movingDeadbandId_, DEFAULT_MOVING_DEADBAND);
    callParamCallbacks();

    if (numAxes > 3 || numAxes <= 0) {
        asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR, "numAxes must be between 1-3 (Requested %d)\n", numAxes);
        return;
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

std::optional<std::array<double, 3>> parse_pgva(std::string_view str) {
    std::array<double, 3> result{};
    for (auto& value : result) {
        auto pos = str.find(',');
        auto token = str.substr(0, pos);
        auto [ptr, ec] = std::from_chars(
            token.data(), token.data() + token.size(), value
        );
        if (ec != std::errc{} || ptr != token.data() + token.size())
            return std::nullopt;
        if (&value != &result.back()) {
            if (pos == std::string_view::npos)
                return std::nullopt;
            str.remove_prefix(pos + 1);
        } else if (pos != std::string_view::npos) {
            return std::nullopt;
        }
    }
    return result;
}

asynStatus CpscMotorController::poll() {
    // FIX:
    // - RSM has 3 channels. Controller box may have a different number?
    // - Also should not hardcode address of RSM module
    constexpr unsigned int NUM_RSM_CHANNELS = 3;
    constexpr unsigned int RSM_MODULE_ADDR = 4;
    if (numAxes_ != NUM_RSM_CHANNELS) {
        return asynError;
    }

    // If we haven't yet, get the stage names from the CpscMotorAxis's
    if (stage_names_.size() < NUM_RSM_CHANNELS) {
        stage_names_.clear();
        stage_names_.reserve(NUM_RSM_CHANNELS);
        for (size_t i = 0; i < NUM_RSM_CHANNELS; ++i) {
            auto paxis = getAxis(i);
            if (!paxis) {
                return asynError;
            } else {
                stage_names_.push_back(paxis->stage_name_);
            }
        }
    }

    // Request positions of all values channels of the RSM
    sprintf(outString_, "PGVA %d %s %s %s",
            RSM_MODULE_ADDR,
            stage_names_[0].c_str(),
            stage_names_[1].c_str(),
            stage_names_[2].c_str());
    if (writeReadController() != asynSuccess) {
        return asynError;
    }

    // Parse return string, store position for each axis
    if (auto positions_m = parse_pgva(inString_)) {
        for (size_t i = 0; i < positions_m->size(); ++i) {
            auto paxis = getAxis(i);
            if (!paxis) {
                return asynError;
            } else {
                long position_nm = DRIVER_RESOLUTION * positions_m->at(i);
                paxis->setDoubleParam(motorPosition_, position_nm); // RRBV [nanometers]
                paxis->setDoubleParam(motorEncoderPosition_, position_nm);
            }
        }
    } else {
        return asynError;
    }

    return asynSuccess;
}

CpscMotorAxis::CpscMotorAxis(CpscMotorController* pC, int axisNo, const char* stage_name)
    : asynMotorAxis(pC, axisNo), pC_(pC), stage_name_(stage_name) {

    axis_index_ = axisNo + 1;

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
    move_state_ = MoveState::Done;
    sprintf(pC_->outString_, "STP %d", axis_index_);
    return pC_->writeReadController();
}

asynStatus CpscMotorAxis::move(double position, int relative, double min_velocity, double max_velocity,
                               double acceleration) {

    move_params_.target = position;
    pC_->getIntegerParam(pC_->temperatureId_, &move_params_.temp);
    pC_->getIntegerParam(axisNo_, pC_->frequencyId_, &move_params_.freq);
    pC_->getIntegerParam(axisNo_, pC_->stepSizeId_, &move_params_.rss);
    pC_->getDoubleParam(axisNo_, pC_->driveFactorId_, &move_params_.df);

    printf("CpscMotorAxis::move()\n");
    printf("Target(nm): %d\n", move_params_.target);
    printf("Temp: %d\n", move_params_.temp);
    printf("Freq: %d\n", move_params_.freq);
    printf("Step size: %d\n", move_params_.rss);
    printf("Drive factor: %lf\n\n", move_params_.df);

    move_state_ = MoveState::Course;

    return asynSuccess;
}

asynStatus CpscMotorAxis::poll(bool* moving) {
    asynStatus asyn_status = asynSuccess;

    double position_nm_double = 0.0;
    pC_->getDoubleParam(axisNo_, pC_->motorPosition_, &position_nm_double);
    long position_nm = static_cast<long>(position_nm_double);

    int done = 1;
    if (move_state_ == MoveState::Done) {
        // Determine if moving with position delta and configurable deadband
        int moving_deadband = 0;
        pC_->getIntegerParam(axisNo_, pC_->movingDeadbandId_, &moving_deadband);
        if (!first_poll_) {
            long delta = std::abs(position_nm - last_pos_);
            if (delta > moving_deadband) {
                done = 0;
            }
        }
        last_pos_ = position_nm;
        first_poll_ = false;
    } else if (move_state_ == MoveState::Course) {

        done = 0;

        // int steps = 100; // TODO: compute this value from PID
        // unsigned int usteps = std::abs(steps);
        // int dir = steps < 0 ? 0 : 1;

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

        int course_threshold = 0;
        pC_->getIntegerParam(axisNo_, pC_->courseThreshId_, &course_threshold);
        int fine_threshold = 0;
        pC_->getIntegerParam(axisNo_, pC_->fineThreshId_, &fine_threshold);
        if (std::abs(position_nm - move_params_.target) <= course_threshold) {
            move_state_ = MoveState::Done;
            done = 1;
        }

        printf("Running[%d]\n", test_count_);
        test_count_++;
        if (test_count_ > 100) {
            test_count_ = 0;
            printf("Done\n");
            move_state_ = MoveState::Done;
            done = 1;
        }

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
    pC->lock();
    new CpscMotorAxis(pC, axis_num, stage_name);
    pC->unlock();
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
