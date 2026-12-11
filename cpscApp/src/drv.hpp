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
    CpscMotorAxis(class CpscMotorController* pC, int axisNo, const char* stage_name);

    void report(FILE* fp, int level) override;
    asynStatus stop(double acceleration) override;
    asynStatus move(double position, int relative, double min_velocity, double max_velocity,
                    double acceleration) override;
    asynStatus poll(bool* moving) override;

  private:
    CpscMotorController* pC_;
    int axis_index_;

    std::string stage_name_;
    long last_pos_ = 0;
    bool first_poll_ = true;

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
    std::vector<std::string> stage_names_;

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
