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
    createParam("MAX_STEPS", asynParamInt32, &maxStepsId_);
    createParam("MOVE_TIMEOUT", asynParamFloat64, &moveTimeoutId_);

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
    setDoubleParam(pC_->motorPGain_, DEFAULT_PID_KP);
    setDoubleParam(pC_->motorIGain_, DEFAULT_PID_KI);
    setDoubleParam(pC_->motorDGain_, DEFAULT_PID_KD);
    setIntegerParam(pC_->maxStepsId_, DEFAULT_MAX_STEPS);
    setDoubleParam(pC_->moveTimeoutId_, DEFAULT_MOVE_TIMEOUT);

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
    printf("Target(nm): %ld\n", move_params_.target);
    printf("Temp: %d\n", move_params_.temp);
    printf("Freq: %d\n", move_params_.freq);
    printf("Step size: %d\n", move_params_.rss);
    printf("Drive factor: %lf\n\n", move_params_.df);

    pid_state_ = PidState{};
    pid_state_.move_start_time = std::chrono::steady_clock::now();
    pid_state_.last_update_time = pid_state_.move_start_time;

    setIntegerParam(pC_->motorStatusProblem_, 0);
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

        long error = move_params_.target - position_nm;
        int course_threshold = 0;
        pC_->getIntegerParam(axisNo_, pC_->courseThreshId_, &course_threshold);

        auto now = std::chrono::steady_clock::now();
        double move_timeout = DEFAULT_MOVE_TIMEOUT;
        pC_->getDoubleParam(axisNo_, pC_->moveTimeoutId_, &move_timeout);
        double elapsed = std::chrono::duration<double>(now - pid_state_.move_start_time).count();

        if (std::abs(error) <= course_threshold) {
            move_state_ = MoveState::Done;
            last_pos_ = position_nm;
            done = 1;
        } else if (move_timeout > 0.0 && elapsed > move_timeout) {
            sprintf(pC_->outString_, "STP %d", drive_slot_);
            pC_->writeReadController();
            move_state_ = MoveState::Done;
            last_pos_ = position_nm;
            setIntegerParam(pC_->motorStatusProblem_, 1);
            done = 1;
        } else {
            double kp = DEFAULT_PID_KP;
            double ki = DEFAULT_PID_KI;
            double kd = DEFAULT_PID_KD;
            int max_steps = DEFAULT_MAX_STEPS;
            pC_->getDoubleParam(axisNo_, pC_->motorPGain_, &kp);
            pC_->getDoubleParam(axisNo_, pC_->motorIGain_, &ki);
            pC_->getDoubleParam(axisNo_, pC_->motorDGain_, &kd);
            pC_->getIntegerParam(axisNo_, pC_->maxStepsId_, &max_steps);
            max_steps = std::clamp(max_steps, 1, CONTROLLER_MAX_STEPS);

            double dt = std::chrono::duration<double>(now - pid_state_.last_update_time).count();
            double p_term = kp * static_cast<double>(error);

            double i_term = 0.0;
            if (!pid_state_.first_step && dt > 0.0 && ki > 0.0) {
                pid_state_.integral += static_cast<double>(error) * dt;
                double max_integral = static_cast<double>(max_steps) / ki;
                pid_state_.integral = std::clamp(pid_state_.integral, -max_integral, max_integral);
            }
            i_term = ki * pid_state_.integral;

            double d_term = 0.0;
            if (!pid_state_.first_step && dt > 0.0) {
                d_term = kd * static_cast<double>(error - pid_state_.prev_error) / dt;
            }

            double output = p_term + i_term + d_term;
            long raw_steps = std::lround(output);
            int dir = (output != 0.0) ? (output > 0.0 ? 1 : 0) : (error > 0 ? 1 : 0);
            long usteps = std::clamp(std::abs(raw_steps), 1L, static_cast<long>(max_steps));

            sprintf(pC_->outString_, "MOV %d %d %d %d %ld %d %s %.1f", drive_slot_, dir,
                    move_params_.freq, move_params_.rss, usteps, move_params_.temp,
                    stage_name_.c_str(), move_params_.df);
            pC_->writeReadController();

            pid_state_.prev_error = error;
            pid_state_.last_update_time = now;
            pid_state_.first_step = false;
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
