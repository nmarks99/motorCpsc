#include "asynDriver.h"
#include "asynMotorAxis.h"
#include "asynMotorController.h"
#include <array>
#include <chrono>
#include <string>

static constexpr int DEFAULT_MOVING_DEADBAND = 50; // nm
static constexpr int DEFAULT_FREQUENCY = 600;      // Hz
static constexpr int DEFAULT_TEMPERATURE = 293;    // K
static constexpr int DEFAULT_STEP_SIZE = 100;      // %
static constexpr double DEFAULT_DRIVE_FACTOR = 1.0;
static constexpr int DEFAULT_MAX_STEPS = 500;
static constexpr int CONTROLLER_MAX_STEPS = 50000;
static constexpr double DEFAULT_MOVE_TIMEOUT = 30.0; // s
static constexpr double DEFAULT_PID_KP = 0.0001;
static constexpr double DEFAULT_PID_KI = 0.0;
static constexpr double DEFAULT_PID_KD = 0.0;

static constexpr int SDC_MIN = 0;
static constexpr int SDC_MAX = 1023;
static constexpr int SDC_IDLE = 205;
static constexpr double SDC_SCAN_GAIN = 0.8;
static constexpr int SDC_MAX_ITERS = 15;
static constexpr int SDC_SETTLE_TIME = 100; // ms
static constexpr int SDC_CALIBRATION_SETTLE_TIME = 500; // ms

class epicsShareClass CpscMotorAxis : public asynMotorAxis {
  public:
    CpscMotorAxis(class CpscMotorController* pC, int axisNo, int drive_slot, int rsm_slot, int rsm_channel,
                  int scanner_slot, const char* stage_name);

    void report(FILE* fp, int level) override;
    asynStatus stop(double acceleration) override;
    asynStatus move(double position, int relative, double min_velocity, double max_velocity,
                    double acceleration) override;
    asynStatus poll(bool* moving) override;
    asynStatus setClosedLoop(bool closed_loop) override;

  private:
    bool poll_coarse(int position_nm, std::chrono::steady_clock::time_point now);
    bool poll_fine(int position_nm, std::chrono::steady_clock::time_point now);
    bool poll_fine_scan(int position_nm, std::chrono::steady_clock::time_point now);
    bool poll_calibrate(int position_nm, std::chrono::steady_clock::time_point now);
    bool start_fine(int position_nm, std::chrono::steady_clock::time_point now);
    asynStatus start_calibrate();
    void send_sdc(int value, std::chrono::steady_clock::time_point now);

    CpscMotorController* pC_;
    int drive_slot_;
    int rsm_slot_;
    int rsm_channel_;
    int scanner_slot_;
    std::string stage_name_;
    int coarse_threshold_ = 0;
    int fine_threshold_ = 0;

    int last_pos_ = 0;
    bool first_poll_ = true;
    asynStatus poll_status_ = asynSuccess;

    // For motion state machine
    enum class MoveState { Done, Coarse, Fine, Calibrate };
    MoveState move_state_ = MoveState::Done;

    // Parameters needed to send a move
    struct MoveParams {
        int target = 0; // nanometers
        int freq = DEFAULT_FREQUENCY;
        double df = DEFAULT_DRIVE_FACTOR;
        int rss = DEFAULT_STEP_SIZE;
        int temp = DEFAULT_TEMPERATURE;
    } move_params_;

    // Tracks PID controller state for coarse motion
    struct PidState {
        double integral = 0.0;
        int prev_error = 0;
        bool first_step = true;
        std::chrono::steady_clock::time_point last_update_time{};
    } pid_state_;

    // Tracks state for fine (scanning) motion
    struct FineStateData {
        int iterations = 0;
        std::chrono::steady_clock::time_point settle_start_time{};
    } fine_state_;

    // Tracks state for two-point scanner calibration
    enum class CalibratePhase { WaitMin, WaitMax };
    struct CalibrateStateData {
        CalibratePhase phase = CalibratePhase::WaitMin;
        int pos_min = 0;
        std::chrono::steady_clock::time_point settle_start_time{};
    } calibrate_state_;

    int current_sdc_ = SDC_IDLE;

    std::chrono::steady_clock::time_point move_start_time_{};

    double compute_pid(int error, std::chrono::steady_clock::time_point now, double max_output);

    friend class CpscMotorController;
};

class epicsShareClass CpscMotorController : public asynMotorController {
  public:
    CpscMotorController(const char* portName, const char* CpscMotorPortName, int numAxes,
                        double movingPollPeriod, double idlePollPeriod);
    void report(FILE* fp, int level) override;
    asynStatus poll() override;
    asynStatus writeInt32(asynUser* pasynUser, epicsInt32 value) override;
    CpscMotorAxis* getAxis(asynUser* pasynUser) override;
    CpscMotorAxis* getAxis(int axisNo) override;

  private:
    static constexpr int MAX_SLOTS = 6;
    static constexpr int RSM_CHANNELS = 3;

    // Represents a single 3-channel RSM module with pointers to the CpscMotorAxis's
    // that are connected to each channel.
    struct RsmGroup {
        std::array<CpscMotorAxis*, RSM_CHANNELS> channels{nullptr, nullptr, nullptr};
    };

    std::array<RsmGroup, MAX_SLOTS> rsm_groups_{};

  protected:
    static constexpr int NUM_PARAMS = 11;
    int frequencyId_;
    int temperatureId_;
    int driveFactorId_;
    int stepSizeId_;
    int movingDeadbandId_;
    int coarseThreshId_;
    int fineThreshId_;
    int maxStepsId_;
    int moveTimeoutId_;
    int calibrateSdcId_;
    int scannerScaleId_;

    friend class CpscMotorAxis;
};
