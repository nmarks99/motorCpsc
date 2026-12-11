#include <array>
#include <string>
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
    CpscMotorAxis(class CpscMotorController* pC, int axisNo, int drive_slot, int rsm_slot, int rsm_channel,
                  const char* stage_name);

    void report(FILE* fp, int level) override;
    asynStatus stop(double acceleration) override;
    asynStatus move(double position, int relative, double min_velocity, double max_velocity,
                    double acceleration) override;
    asynStatus poll(bool* moving) override;

  private:
    CpscMotorController* pC_;
    int drive_slot_;
    int rsm_slot_;
    int rsm_channel_;

    std::string stage_name_;
    long last_pos_ = 0;
    bool first_poll_ = true;
    asynStatus poll_status_ = asynSuccess;

    int test_count_ = 0;

    // For motion state machine
    enum class MoveState {
        Done,
        Course,
        Fine
    };
    MoveState move_state_ = MoveState::Done;

    // Parameters needed to send a move
    struct MoveParams {
        int target; // nanometers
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
    asynStatus poll() override;
    CpscMotorAxis* getAxis(asynUser* pasynUser) override;
    CpscMotorAxis* getAxis(int axisNo) override;

  private:
    static constexpr int MAX_SLOTS = 6;
    static constexpr int RSM_CHANNELS = 3;

    // Represents a single RSM module with up to three axes connected to it
    struct RsmGroup {
        std::array<CpscMotorAxis*, RSM_CHANNELS> channels{nullptr, nullptr, nullptr};
    };

    std::array<RsmGroup, MAX_SLOTS> rsm_groups_{};

  protected:
    static constexpr int NUM_PARAMS = 7;
    int frequencyId_;
    int temperatureId_;
    int driveFactorId_;
    int stepSizeId_;
    int movingDeadbandId_;
    int courseThreshId_;
    int fineThreshId_;

    friend class CpscMotorAxis;
};
