#include <string>
#include <atomic>
#include <chrono>

#include "asynDriver.h"
#include "asynMotorAxis.h"
#include "asynMotorController.h"

static constexpr int DEFAULT_MOVING_DEADBAND = 50; // nm
static constexpr int DEFAULT_FREQUENCY = 600.0; // Hz
static constexpr int DEFAULT_TEMPERATURE = 293; // K
static constexpr int DEFAULT_STEP_SIZE = 100; // %
static constexpr double DEFAULT_DRIVE_FACTOR = 1.0;

class epicsShareClass CpscMotorAxis : public asynMotorAxis {
  public:
    CpscMotorAxis(class CpscMotorController* pC, int axisNo, const char* stage_name);

    void report(FILE* fp, int level) override;
    asynStatus stop(double acceleration) override;
    asynStatus move(double position, int relative, double min_velocity, double max_velocity,
                    double acceleration) override;
    asynStatus poll(bool* moving) override;

  private:
    CpscMotorController* pC_;
    int axisIndex_;
    std::string stage_name_;
    double last_pos_ = 0.0;
    bool first_poll_ = true;

    int test_count_ = 0;
    std::chrono::steady_clock::time_point poll_tp_last{};

    enum class MoveState {
        Done,
        Course,
        Fine
    };
    MoveState move_state_ = MoveState::Done;

    struct MoveParams {
        double target; // meters
        int freq = DEFAULT_FREQUENCY;
        double df = DEFAULT_DRIVE_FACTOR;
        int rss = DEFAULT_STEP_SIZE;
        int temp = DEFAULT_TEMPERATURE;
    } move_params_;

    friend class CpscMotorController;
};

class epicsShareClass CpscMotorController : public asynMotorController {
  public:
    CpscMotorController(const char* portName, const char* CpscMotorPortName, int numAxes,
                        double movingPollPeriod, double idlePollPeriod);
    void report(FILE* fp, int level) override;
    CpscMotorAxis* getAxis(asynUser* pasynUser) override;
    CpscMotorAxis* getAxis(int axisNo) override;

  protected:
    static constexpr int NUM_PARAMS = 9;
    int CpscFrequencyIndex_;
    int CpscTemperatureIndex_;
    int CpscDriveFactorIndex_;
    int CpscStepSizeIndex_;
    int CpscMovingDeadbandIndex_;
    int CpscFeedbackEnableIndex_;
    int CpscFeedbackDoneIndex_;

    friend class CpscMotorAxis;
};
