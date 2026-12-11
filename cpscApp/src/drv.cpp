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

constexpr long DRIVER_RESOLUTION = 1e9;   // controller reports in meters with nanometer precision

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

    if (numAxes > 6 || numAxes <= 0) {
        asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR, "numAxes must be between 1-6 (Requested %d)\n", numAxes);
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

std::optional<double> parse_pgv(std::string_view str) {
    double value = 0.0;
    auto [ptr, ec] = std::from_chars(str.data(), str.data() + str.size(), value);
    if (ec != std::errc{} || ptr != str.data() + str.size()) {
        return std::nullopt;
    }
    return value;
}

asynStatus CpscMotorController::poll() {
    for (int slot_idx = 0; slot_idx < MAX_SLOTS; ++slot_idx) {
        const auto& channels = rsm_groups_[slot_idx].channels;
        int rsm_slot = slot_idx + 1;

        // If all RSM channels are assigned to an axis
        bool all_assigned = std::all_of(channels.begin(), channels.end(),
                                        [](CpscMotorAxis* p) { return p != nullptr; });

        if (all_assigned) {
            sprintf(outString_, "PGVA %d %s %s %s", rsm_slot,
                    channels[0]->stage_name_.c_str(),
                    channels[1]->stage_name_.c_str(),
                    channels[2]->stage_name_.c_str());
            if (writeReadController() != asynSuccess) {
                for (auto* paxis : channels) {
                    paxis->poll_status_ = asynError;
                }
                continue;
            }

            if (auto positions_m = parse_pgva(inString_)) {
                for (size_t ch = 0; ch < channels.size(); ++ch) {
                    long position_nm = DRIVER_RESOLUTION * (*positions_m)[ch];
                    channels[ch]->poll_status_ = asynSuccess;
                    channels[ch]->setDoubleParam(motorPosition_, position_nm);
                    channels[ch]->setDoubleParam(motorEncoderPosition_, position_nm);
                }
            } else {
                for (auto* paxis : channels) {
                    paxis->poll_status_ = asynError;
                }
            }
        } else {
            // handles case where only 1 or 2 channels on the RSM have an axis assigned to it
            for (int ch = 0; ch < RSM_CHANNELS; ++ch) {
                CpscMotorAxis* paxis = channels[ch];
                if (!paxis) {
                    continue;
                }

                sprintf(outString_, "PGV %d %d %s", rsm_slot, ch + 1, paxis->stage_name_.c_str());
                if (writeReadController() != asynSuccess) {
                    paxis->poll_status_ = asynError;
                    continue;
                }

                if (auto position_m = parse_pgv(inString_)) {
                    long position_nm = DRIVER_RESOLUTION * (*position_m);
                    paxis->poll_status_ = asynSuccess;
                    paxis->setDoubleParam(motorPosition_, position_nm);
                    paxis->setDoubleParam(motorEncoderPosition_, position_nm);
                } else {
                    paxis->poll_status_ = asynError;
                }
            }
        }
    }

    return asynSuccess;
}

CpscMotorAxis::CpscMotorAxis(CpscMotorController* pC, int axisNo, int drive_slot, int rsm_slot,
                             int rsm_channel, const char* stage_name)
    : asynMotorAxis(pC, axisNo), pC_(pC), drive_slot_(drive_slot), rsm_slot_(rsm_slot),
      rsm_channel_(rsm_channel), stage_name_(stage_name) {

    if (rsm_slot_ >= 1 && rsm_slot_ <= CpscMotorController::MAX_SLOTS && rsm_channel_ >= 1 &&
        rsm_channel_ <= CpscMotorController::RSM_CHANNELS) {
        pC_->rsm_groups_[rsm_slot_ - 1].channels[rsm_channel_ - 1] = this;
    }

    setIntegerParam(pC_->motorStatusHasEncoder_, 1);
    setIntegerParam(pC_->motorStatusGainSupport_, 1);

    callParamCallbacks();
}

void CpscMotorAxis::report(FILE* fp, int level) {
    if (level > 0) {
        fprintf(fp, "  Axis #%d, drive_slot=%d, rsm_slot=%d, rsm_channel=%d, stage=%s\n",
                axisNo_, drive_slot_, rsm_slot_, rsm_channel_, stage_name_.c_str());
    }
    asynMotorAxis::report(fp, level);
}

asynStatus CpscMotorAxis::stop(double acceleration) {
    move_state_ = MoveState::Done;
    sprintf(pC_->outString_, "STP %d", drive_slot_);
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
    if (poll_status_ != asynSuccess) {
        setIntegerParam(pC_->motorStatusCommsError_, 1);
        callParamCallbacks();
        *moving = false;
        return poll_status_;
    }
    setIntegerParam(pC_->motorStatusCommsError_, 0);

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
    return asynSuccess;
}

extern "C" int CpscMotorCreateAxis(const char* ctrl_port, int axis_num, int drive_slot, int rsm_slot,
                                   int rsm_channel, const char* stage_name) {
    CpscMotorController* pC;
    pC = (CpscMotorController*)findAsynPortDriver(ctrl_port);
    if (!pC) {
        printf("CpscMotorCreateAxis: Error: controller %s not found\n", ctrl_port);
        return asynError;
    }
    if (drive_slot < 1 || drive_slot > 6) {
        printf("CpscMotorCreateAxis: Error: drive_slot must be 1-6 (got %d)\n", drive_slot);
        return asynError;
    }
    if (rsm_slot < 1 || rsm_slot > 6 || rsm_channel < 1 || rsm_channel > 3) {
        printf("CpscMotorCreateAxis: Error: valid RSM slot (1-6) and channel (1-3) required "
               "(got slot=%d, channel=%d); open-loop operation without an RSM is not supported\n",
               rsm_slot, rsm_channel);
        return asynError;
    }
    pC->lock();
    new CpscMotorAxis(pC, axis_num, drive_slot, rsm_slot, rsm_channel, stage_name);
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
static const iocshArg CpscMotorCreateAxisArg2 = {"Drive slot (1-6)", iocshArgInt};
static const iocshArg CpscMotorCreateAxisArg3 = {"RSM slot (1-6)", iocshArgInt};
static const iocshArg CpscMotorCreateAxisArg4 = {"RSM channel (1-3)", iocshArgInt};
static const iocshArg CpscMotorCreateAxisArg5 = {"Stage name", iocshArgString};
static const iocshArg* const CpscMotorCreateAxisArgs[] = {
    &CpscMotorCreateAxisArg0, &CpscMotorCreateAxisArg1, &CpscMotorCreateAxisArg2,
    &CpscMotorCreateAxisArg3, &CpscMotorCreateAxisArg4, &CpscMotorCreateAxisArg5};
static const iocshFuncDef CpscMotorCreateAxisDef = {"CpscMotorCreateAxis", 6, CpscMotorCreateAxisArgs};

static void CpscMotorCreateAxisCallFunc(const iocshArgBuf* args) {
    CpscMotorCreateAxis(args[0].sval, args[1].ival, args[2].ival, args[3].ival, args[4].ival, args[5].sval);
}

static void CpscMotorRegister(void) {
    iocshRegister(&CpscMotorCreateControllerDef, CpscMotorCreateControllerCallFunc);
    iocshRegister(&CpscMotorCreateAxisDef, CpscMotorCreateAxisCallFunc);
}

extern "C" {
epicsExportRegistrar(CpscMotorRegister);
}
