#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <optional>
#include <string>

#include <asynOctetSyncIO.h>
#include <epicsExport.h>
#include <epicsThread.h>
#include <iocsh.h>

#include "drv.hpp"

constexpr int DRIVER_RESOLUTION = 1e9; // controller reports in meters with nanometer precision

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
    createParam("COARSE_THRESH", asynParamInt32, &coarseThreshId_);
    createParam("FINE_THRESH", asynParamInt32, &fineThreshId_);
    createParam("MAX_STEPS", asynParamInt32, &maxStepsId_);
    createParam("MOVE_TIMEOUT", asynParamFloat64, &moveTimeoutId_);
    createParam("CALIBRATE_SDC", asynParamInt32, &calibrateSdcId_);
    createParam("SCANNER_SCALE", asynParamFloat64, &scannerScaleId_);

    if (numAxes > 6 || numAxes <= 0) {
        asynPrint(this->pasynUserSelf, ASYN_TRACE_ERROR, "numAxes must be between 1-6 (Requested %d)\n",
                  numAxes);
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
    fprintf(fp, "    numAxes = %d\n", numAxes_);
    fprintf(fp, "    Moving poll period = %f sec\n", movingPollPeriod_);
    fprintf(fp, "    Idle poll period = %f sec\n", idlePollPeriod_);

    // Call the base class method
    asynMotorController::report(fp, level);
}

CpscMotorAxis* CpscMotorController::getAxis(asynUser* pasynUser) {
    return static_cast<CpscMotorAxis*>(asynMotorController::getAxis(pasynUser));
}

CpscMotorAxis* CpscMotorController::getAxis(int axisNo) {
    return static_cast<CpscMotorAxis*>(asynMotorController::getAxis(axisNo));
}

asynStatus CpscMotorController::writeInt32(asynUser* pasynUser, epicsInt32 value) {
    int function = pasynUser->reason;
    if (function == calibrateSdcId_) {
        CpscMotorAxis* pAxis = getAxis(pasynUser);
        if (!pAxis) {
            return asynError;
        }
        asynStatus status = pAxis->start_calibrate();
        if (status == asynSuccess) {
            wakeupPoller(); // so we start calibration immediately
        }
        return status;
    }
    return asynMotorController::writeInt32(pasynUser, value);
}

std::optional<std::array<double, 3>> parse_pgva(std::string_view str) {
    std::array<double, 3> result{};
    for (auto& value : result) {
        auto pos = str.find(',');
        auto token = str.substr(0, pos);
        auto [ptr, ec] = std::from_chars(token.data(), token.data() + token.size(), value);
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
        bool all_assigned =
            std::all_of(channels.begin(), channels.end(), [](CpscMotorAxis* p) { return p != nullptr; });

        if (all_assigned) {
            sprintf(outString_, "PGVA %d %s %s %s", rsm_slot, channels[0]->stage_name_.c_str(),
                    channels[1]->stage_name_.c_str(), channels[2]->stage_name_.c_str());
            if (writeReadController() != asynSuccess) {
                for (auto* paxis : channels) {
                    paxis->poll_status_ = asynError;
                }
                continue;
            }

            if (auto positions_m = parse_pgva(inString_)) {
                for (size_t ch = 0; ch < channels.size(); ++ch) {
                    int position_nm = DRIVER_RESOLUTION * (*positions_m)[ch];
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
                    int position_nm = DRIVER_RESOLUTION * (*position_m);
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
                             int rsm_channel, int scanner_slot, const char* stage_name)
    : asynMotorAxis(pC, axisNo), pC_(pC), drive_slot_(drive_slot), rsm_slot_(rsm_slot),
      rsm_channel_(rsm_channel), scanner_slot_(scanner_slot), stage_name_(stage_name) {

    if (rsm_slot_ >= 1 && rsm_slot_ <= CpscMotorController::MAX_SLOTS && rsm_channel_ >= 1 &&
        rsm_channel_ <= CpscMotorController::RSM_CHANNELS) {
        pC_->rsm_groups_[rsm_slot_ - 1].channels[rsm_channel_ - 1] = this;
    } else {
        asynPrint(pasynUser_, ASYN_TRACE_ERROR, "Invalid RSM slot %d\n", rsm_slot_);
    }

    setIntegerParam(pC_->motorStatusHasEncoder_, 1);
    setIntegerParam(pC_->motorStatusGainSupport_, 1);
    setDoubleParam(pC_->motorPGain_, DEFAULT_PID_KP);
    setDoubleParam(pC_->motorIGain_, DEFAULT_PID_KI);
    setDoubleParam(pC_->motorDGain_, DEFAULT_PID_KD);
    setIntegerParam(pC_->maxStepsId_, DEFAULT_MAX_STEPS);
    setDoubleParam(pC_->moveTimeoutId_, DEFAULT_MOVE_TIMEOUT);
    setDoubleParam(pC_->scannerScaleId_, 0.0);

    callParamCallbacks();
}

void CpscMotorAxis::report(FILE* fp, int level) {
    if (level > 0) {
        std::string msg =
            "    Axis #%d:\n"
            "      Stage = %s\n"
            "      Drive slot = %d\n"
            "      RSM slot = %d\n"
            "      RSM channel = %d\n"
            "      Scanner slot = %d\n";
        fprintf(fp, msg.c_str(),
                axisNo_, stage_name_.c_str(), drive_slot_, rsm_slot_, rsm_channel_, scanner_slot_);
    }
    asynMotorAxis::report(fp, level);
}

// The motor record's .CNEN is used by this driver to
// select if fine piezo scanning motion will be used.
asynStatus CpscMotorAxis::setClosedLoop(bool closed_loop) {
    setIntegerParam(pC_->motorStatusPowerOn_, closed_loop ? 1 : 0);
    callParamCallbacks();
    return asynSuccess;
}

// Stops the axis. If there is a scanning piezo
// associated with this axis, stops that too.
asynStatus CpscMotorAxis::stop(double acceleration) {
    asynStatus asyn_status = asynSuccess;
    move_state_ = MoveState::Done;
    current_sdc_ = SDC_IDLE;

    sprintf(pC_->outString_, "STP %d", drive_slot_);
    pC_->writeReadController();

    if (scanner_slot_ != 0 && drive_slot_ != scanner_slot_) {
        sprintf(pC_->outString_, "STP %d", scanner_slot_);
        pC_->writeReadController();
    }

    return asyn_status;
}

void CpscMotorAxis::send_sdc(int value, std::chrono::steady_clock::time_point now) {
    current_sdc_ = std::clamp(value, SDC_MIN, SDC_MAX);
    sprintf(pC_->outString_, "SDC %d %d", scanner_slot_, current_sdc_);
    pC_->writeReadController();
    fine_state_.settle_start_time = now;
}

asynStatus CpscMotorAxis::start_calibrate() {
    if (scanner_slot_ <= 0) {
        asynPrint(pasynUser_, ASYN_TRACE_ERROR,
                  "CpscMotorAxis::start_calibrate: axis %d has no scanner slot\n", axisNo_);
        return asynError;
    }
    if (move_state_ != MoveState::Done) {
        asynPrint(pasynUser_, ASYN_TRACE_ERROR,
                  "CpscMotorAxis::start_calibrate: Cannot start because axis %d is moving\n", axisNo_);
        return asynError;
    }

    auto now = std::chrono::steady_clock::now();
    move_start_time_ = now;
    calibrate_state_ = CalibrateStateData{};
    calibrate_state_.settle_start_time = now;
    setIntegerParam(pC_->motorStatusProblem_, 0);
    setIntegerParam(pC_->motorStatusDone_, 0);
    setIntegerParam(pC_->motorStatusMoving_, 1);
    move_state_ = MoveState::Calibrate;
    send_sdc(SDC_MIN, now);
    callParamCallbacks();
    return asynSuccess;
}

bool CpscMotorAxis::start_fine(int position_nm, std::chrono::steady_clock::time_point now) {
    int cnen = 0;
    pC_->getIntegerParam(axisNo_, pC_->motorClosedLoop_, &cnen);
    if (!cnen || scanner_slot_ <= 0) {
        return false;
    }

    double scale = 0.0;
    pC_->getDoubleParam(axisNo_, pC_->scannerScaleId_, &scale);
    if (scale == 0.0) {
        return false;
    }

    int error_nm = std::abs(move_params_.target - position_nm);
    if (error_nm <= fine_threshold_) {
        return false;
    }

    fine_state_ = FineStateData{};
    move_state_ = MoveState::Fine;
    return !poll_fine_scan(position_nm, now);
}

asynStatus CpscMotorAxis::move(double position, int relative, double min_velocity, double max_velocity,
                               double acceleration) {

    move_params_.target = position;
    pC_->getIntegerParam(pC_->temperatureId_, &move_params_.temp);
    pC_->getIntegerParam(axisNo_, pC_->frequencyId_, &move_params_.freq);
    pC_->getIntegerParam(axisNo_, pC_->stepSizeId_, &move_params_.rss);
    pC_->getDoubleParam(axisNo_, pC_->driveFactorId_, &move_params_.df);

    double position_now = 0.0;
    pC_->getDoubleParam(axisNo_, pC_->motorPosition_, &position_now);
    int error_nm = std::abs(static_cast<int>(position_now - position));

    auto now = std::chrono::steady_clock::now();
    if (error_nm >= coarse_threshold_) {
        move_start_time_ = now;
        pid_state_ = PidState{};
        pid_state_.last_update_time = now;
        if (drive_slot_ == scanner_slot_) {
            current_sdc_ = SDC_IDLE;
        }
        setIntegerParam(pC_->motorStatusProblem_, 0);
        move_state_ = MoveState::Coarse;
    } else if (start_fine(static_cast<int>(position_now), now)) {
        move_start_time_ = now;
        setIntegerParam(pC_->motorStatusProblem_, 0);
    }

    return asynSuccess;
}

double CpscMotorAxis::compute_pid(int error, std::chrono::steady_clock::time_point now, double max_output) {
    double kp = DEFAULT_PID_KP;
    double ki = DEFAULT_PID_KI;
    double kd = DEFAULT_PID_KD;
    pC_->getDoubleParam(axisNo_, pC_->motorPGain_, &kp);
    pC_->getDoubleParam(axisNo_, pC_->motorIGain_, &ki);
    pC_->getDoubleParam(axisNo_, pC_->motorDGain_, &kd);

    double dt = std::chrono::duration<double>(now - pid_state_.last_update_time).count();
    double p_term = kp * static_cast<double>(error);

    double i_term = 0.0;
    if (!pid_state_.first_step && dt > 0.0 && ki > 0.0) {
        pid_state_.integral += static_cast<double>(error) * dt;
        double max_integral = max_output / ki;
        pid_state_.integral = std::clamp(pid_state_.integral, -max_integral, max_integral);
    }
    i_term = ki * pid_state_.integral;

    double d_term = 0.0;
    if (!pid_state_.first_step && dt > 0.0) {
        d_term = kd * static_cast<double>(error - pid_state_.prev_error) / dt;
    }

    pid_state_.prev_error = error;
    pid_state_.last_update_time = now;
    pid_state_.first_step = false;

    return p_term + i_term + d_term;
}

bool CpscMotorAxis::poll_coarse(int position_nm, std::chrono::steady_clock::time_point now) {
    bool done = false;
    int error = move_params_.target - position_nm;
    if (std::abs(error) <= coarse_threshold_) {
        sprintf(pC_->outString_, "STP %d", drive_slot_);
        pC_->writeReadController();
        if (!start_fine(position_nm, now)) {
            move_state_ = MoveState::Done;
            last_pos_ = position_nm;
            done = true;
        }
    } else {
        int max_steps = DEFAULT_MAX_STEPS;
        pC_->getIntegerParam(axisNo_, pC_->maxStepsId_, &max_steps);
        max_steps = std::clamp(max_steps, 1, CONTROLLER_MAX_STEPS);

        double u = compute_pid(error, now, static_cast<double>(max_steps));
        int dir = (u != 0.0) ? (u > 0.0 ? 1 : 0) : (error > 0 ? 1 : 0);
        int usteps = std::clamp(static_cast<int>(std::abs(std::lround(u))), 1, max_steps);

        sprintf(pC_->outString_, "MOV %d %d %d %d %d %d %s %.1f", drive_slot_, dir, move_params_.freq,
                move_params_.rss, usteps, move_params_.temp, stage_name_.c_str(), move_params_.df);
        pC_->writeReadController();
    }

    return done;
}

bool CpscMotorAxis::poll_fine_scan(int position_nm, std::chrono::steady_clock::time_point now) {
    int error = move_params_.target - position_nm;
    if (std::abs(error) <= fine_threshold_) {
        asynPrint(pasynUser_, ASYN_TRACEIO_DRIVER,
                  "Fine move complete: pos=%d nm, target=%d nm, sdc=%d, iters=%d\n", position_nm,
                  move_params_.target, current_sdc_, fine_state_.iterations);
        move_state_ = MoveState::Done;
        last_pos_ = position_nm;
        return true;
    }

    if (fine_state_.iterations >= SDC_MAX_ITERS) {
        asynPrint(pasynUser_, ASYN_TRACE_ERROR,
                  "Fine scan max iterations reached: pos=%d nm, target=%d nm, error=%d nm, sdc=%d\n",
                  position_nm, move_params_.target, error, current_sdc_);
        move_state_ = MoveState::Done;
        last_pos_ = position_nm;
        return true;
    }

    double scale = 0.0;
    pC_->getDoubleParam(axisNo_, pC_->scannerScaleId_, &scale);
    if (scale == 0.0) {
        move_state_ = MoveState::Done;
        last_pos_ = position_nm;
        return true;
    }

    double raw_delta = SDC_SCAN_GAIN * static_cast<double>(error) / scale;
    int delta_sdc = static_cast<int>(std::lround(raw_delta));
    if (delta_sdc == 0) {
        delta_sdc = (raw_delta > 0.0) ? 1 : -1;
    }
    int next_sdc = std::clamp(current_sdc_ + delta_sdc, SDC_MIN, SDC_MAX);

    if (next_sdc == current_sdc_) {
        asynPrint(pasynUser_, ASYN_TRACE_ERROR,
                  "Cannot reach target %d with scanner: saturated at sdc=%d, pos=%d nm\n",
                  move_params_.target, current_sdc_, position_nm);
        move_state_ = MoveState::Done;
        last_pos_ = position_nm;
        return true;
    }

    fine_state_.iterations++;
    send_sdc(next_sdc, now);
    return false;
}

bool CpscMotorAxis::poll_fine(int position_nm, std::chrono::steady_clock::time_point now) {
    auto settle_elapsed_ms =
        std::chrono::duration_cast<std::chrono::milliseconds>(now - fine_state_.settle_start_time);
    if (settle_elapsed_ms.count() < SDC_SETTLE_TIME) {
        return false;
    }
    return poll_fine_scan(position_nm, now);
}

bool CpscMotorAxis::poll_calibrate(int position_nm, std::chrono::steady_clock::time_point now) {
    auto settle_elapsed_ms =
        std::chrono::duration_cast<std::chrono::milliseconds>(now - calibrate_state_.settle_start_time);
    if (settle_elapsed_ms.count() < SDC_CALIBRATION_SETTLE_TIME) {
        return false;
    }

    if (calibrate_state_.phase == CalibratePhase::WaitMin) {
        calibrate_state_.pos_min = position_nm;
        send_sdc(SDC_MAX, now);
        calibrate_state_.settle_start_time = now;
        calibrate_state_.phase = CalibratePhase::WaitMax;
        return false;
    }

    // SDC is at max now, so this is the measured SDC travel range in nm
    int pos_delta = position_nm - calibrate_state_.pos_min;
    sprintf(pC_->outString_, "STP %d", scanner_slot_);
    pC_->writeReadController();
    current_sdc_ = SDC_IDLE;

    int moving_deadband = DEFAULT_MOVING_DEADBAND;
    pC_->getIntegerParam(axisNo_, pC_->movingDeadbandId_, &moving_deadband);

    if (std::abs(pos_delta) <= moving_deadband) {
        asynPrint(pasynUser_, ASYN_TRACE_ERROR,
                  "CpscMotorAxis::poll_calibrate: axis %d calibration failed, no motion detected (delta=%d nm)\n",
                  axisNo_, pos_delta);
        setIntegerParam(pC_->motorStatusProblem_, 1);
    } else {
        // Compute nm/sdc count
        double scale = static_cast<double>(pos_delta) / (SDC_MAX - SDC_MIN);
        setDoubleParam(pC_->scannerScaleId_, scale);
        asynPrint(pasynUser_, ASYN_TRACEIO_DRIVER,
                  "CpscMotorAxis::poll_calibrate: axis %d scale = %.4f nm/sdc (delta=%d nm)\n", axisNo_,
                  scale, pos_delta);
    }

    move_state_ = MoveState::Done;
    last_pos_ = position_nm;
    return true;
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
    int position_nm = static_cast<int>(position_nm_double);

    pC_->getIntegerParam(axisNo_, pC_->coarseThreshId_, &coarse_threshold_);
    pC_->getIntegerParam(axisNo_, pC_->fineThreshId_, &fine_threshold_);

    int done = 1;
    if (move_state_ == MoveState::Done) {
        // Determine if moving with position delta and configurable deadband
        int moving_deadband = 0;
        pC_->getIntegerParam(axisNo_, pC_->movingDeadbandId_, &moving_deadband);
        if (!first_poll_) {
            int delta = std::abs(position_nm - last_pos_);
            if (delta > moving_deadband) {
                done = 0;
            }
        }
        last_pos_ = position_nm;
        first_poll_ = false;
    } else {
        done = 0;

        auto now = std::chrono::steady_clock::now();
        double move_timeout = DEFAULT_MOVE_TIMEOUT;
        pC_->getDoubleParam(axisNo_, pC_->moveTimeoutId_, &move_timeout);
        double elapsed = std::chrono::duration<double>(now - move_start_time_).count();

        if (move_timeout > 0.0 && elapsed > move_timeout) {
            stop(0);
            last_pos_ = position_nm;
            setIntegerParam(pC_->motorStatusProblem_, 1);
            done = 1;
        } else if (move_state_ == MoveState::Coarse) {
            done = poll_coarse(position_nm, now);
        } else if (move_state_ == MoveState::Fine) {
            done = poll_fine(position_nm, now);
        } else if (move_state_ == MoveState::Calibrate) {
            done = poll_calibrate(position_nm, now);
        }

    }

    *moving = !done;
    setIntegerParam(pC_->motorStatusDone_, done);
    setIntegerParam(pC_->motorStatusMoving_, !done);

    callParamCallbacks();
    return asynSuccess;
}

extern "C" int CpscMotorCreateAxis(const char* ctrl_port, int axis_num, int drive_slot, int rsm_slot,
                                   int rsm_channel, int scanner_slot, const char* stage_name) {
    CpscMotorController* pC;
    pC = (CpscMotorController*)findAsynPortDriver(ctrl_port);
    if (!pC) {
        asynPrint(nullptr, ASYN_TRACE_ERROR, "CpscMotorCreateAxis: Error: controller %s not found\n",
                  ctrl_port);
        return asynError;
    }
    if (drive_slot < 1 || drive_slot > 6) {
        asynPrint(nullptr, ASYN_TRACE_ERROR, "CpscMotorCreateAxis: Error: drive_slot must be 1-6 (got %d)\n",
                  drive_slot);
        return asynError;
    }
    if (scanner_slot < 0 || scanner_slot > 6) {
        asynPrint(nullptr, ASYN_TRACE_ERROR,
                  "CpscMotorCreateAxis: Error: scanner_slot must be 0-6 (got %d)\n", scanner_slot);
        return asynError;
    }
    if (rsm_slot < 1 || rsm_slot > 6 || rsm_channel < 1 || rsm_channel > 3) {
        asynPrint(nullptr, ASYN_TRACE_ERROR,
                  "CpscMotorCreateAxis: Error: valid RSM slot (1-6) and channel (1-3) required "
                  "(got slot=%d, channel=%d); open-loop operation without an RSM is not supported\n",
                  rsm_slot, rsm_channel);
        return asynError;
    }
    pC->lock();
    new CpscMotorAxis(pC, axis_num, drive_slot, rsm_slot, rsm_channel, scanner_slot, stage_name);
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
static const iocshArg CpscMotorCreateAxisArg5 = {"Scanner slot (1-6)", iocshArgInt};
static const iocshArg CpscMotorCreateAxisArg6 = {"Stage name", iocshArgString};
static const iocshArg* const CpscMotorCreateAxisArgs[] = {
    &CpscMotorCreateAxisArg0, &CpscMotorCreateAxisArg1, &CpscMotorCreateAxisArg2, &CpscMotorCreateAxisArg3,
    &CpscMotorCreateAxisArg4, &CpscMotorCreateAxisArg5, &CpscMotorCreateAxisArg6};
static const iocshFuncDef CpscMotorCreateAxisDef = {"CpscMotorCreateAxis", 7, CpscMotorCreateAxisArgs};

static void CpscMotorCreateAxisCallFunc(const iocshArgBuf* args) {
    CpscMotorCreateAxis(args[0].sval, args[1].ival, args[2].ival, args[3].ival, args[4].ival, args[5].ival,
                        args[6].sval);
}

static void CpscMotorRegister(void) {
    iocshRegister(&CpscMotorCreateControllerDef, CpscMotorCreateControllerCallFunc);
    iocshRegister(&CpscMotorCreateAxisDef, CpscMotorCreateAxisCallFunc);
}

extern "C" {
epicsExportRegistrar(CpscMotorRegister);
}
