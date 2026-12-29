/**
 * @file    rip_firmware_system.cc
 * @brief   Gazebo (gz-sim 8) system plugin: runs the UNMODIFIED firmware against
 *          the Gazebo physics engine (firmware-in-the-loop on a 3D plant).
 *
 * Same signal path as the SIL bench (host/sil/sil_main.c), with Gazebo/DART in
 * place of the RK4 plant. Every 1 ms of simulation time:
 *   joint angles -> encoder counts + IS ADC values -> control ISR -> background
 *   loop -> PWM compare values -> motor voltage
 * and on every physics step the motor torque kv*V - be*dtheta is applied to the
 * arm joint (zero with the bridge off: open terminals, as in plant.c). The
 * firmware talks to the simulated BSP host/sil/bsp_sim.c, shared with the SIL bench.
 *
 * Topics (prefix set by <topic_prefix>, default /rip)
 *   <p>/state    gz.msgs.Double_V   out  truth + firmware status, layout StateField below
 *   <p>/uart_tx  gz.msgs.Bytes      out  raw UART bytes: telemetry frames, command replies
 *   <p>/lcd      gz.msgs.StringMsg  out  LCD content, two rows separated by '\n' (5 Hz)
 *   <p>/uart_rx  gz.msgs.StringMsg  in   command line for the firmware ("status", "set kE 1200")
 *   <p>/button   gz.msgs.StringMsg  in   "start" / "stop": hold that HMI button for 100 ms
 *
 * With the environment variable RIP_GZ_LOG_DIR=<dir> the plugin also writes
 * <dir>/gz_truth.csv and <dir>/gz_uart.bin in the formats of rip_sil
 * (sil_truth.csv, sil_uart.bin), so the SIL tools can compare both plants.
 *
 * The firmware keeps its state in globals: only one instance per process.
 */
#include <gz/common/Console.hh>
#include <gz/msgs/bytes.pb.h>
#include <gz/msgs/double_v.pb.h>
#include <gz/msgs/stringmsg.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/Joint.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/World.hh>
#include <gz/transport/Node.hh>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

extern "C" {
#include "app.h"
#include "board_config.h"
#include "rip_params_autogen.h"
#include "sil_plant_autogen.h"
#include "sim_io.h"
}

namespace rip
{

/** Layout of the gz.msgs.Double_V on <prefix>/state (gazebo/rip_dashboard.py uses the same order). */
enum StateField : int {
    ST_T = 0,        // simulation time [s]
    ST_THETA,        // arm angle, Gazebo truth [rad] (unwrapped)
    ST_ALPHA,        // pendulum angle, Gazebo truth [rad], wrapped to [-pi, pi), 0 = upright
    ST_DTHETA,       // [rad/s]
    ST_DALPHA,       // [rad/s]
    ST_VOLTAGE,      // motor voltage applied by the bridge [V] (0 when off)
    ST_CURRENT,      // motor current (V - ke*u*dtheta)/Rm [A]
    ST_ENERGY,       // pendulum energy from the truth, eq. (3.54) [J]
    ST_APP_STATE,    // 0 IDLE, 1 ARMING, 2 RUN, 3 FAULT
    ST_MODE,         // as telemetry: 0 swing-up, 1 balance, 2 open loop, 255 off
    ST_FAULTS,       // latched safety fault bits
    ST_CURRENT_MEAS, // firmware current measurement (IS pin; 0 while duty < BOARD_IS_MIN_DUTY)
    ST_ENERGY_EST,   // firmware energy estimate (filtered rates)
    ST_COUNT
};

namespace
{
using Duration = std::chrono::steady_clock::duration; /* gz-sim time, integer nanoseconds */

constexpr Duration kTick        = std::chrono::milliseconds(1); // firmware control period
constexpr double   kTickS       = 1e-3;
constexpr int64_t  kButtonTicks = 100; // a button press lasts 100 ms (debounced by the firmware)
constexpr uint32_t kLcdTicks    = 200; // LCD topic period [ticks]
constexpr double   kIsLsbAmps   = (BOARD_ADC_VREF_V / (double)BOARD_ADC_FULL_SCALE) / BOARD_IS_R_OHM * BOARD_IS_KILIS;

std::atomic<int> g_instances{0};

double seconds(const Duration &d)
{
    return std::chrono::duration<double>(d).count();
}

double wrapPi(double a)
{
    a = std::fmod(a + M_PI, 2.0 * M_PI);
    if (a < 0.0) {
        a += 2.0 * M_PI;
    }
    return a - M_PI;
}

double first(const std::optional<std::vector<double>> &v)
{
    return (v && !v->empty()) ? v->front() : 0.0; /* empty before the first physics step: rest pose */
}
} // namespace

class FirmwareSystem final : public gz::sim::System,
                             public gz::sim::ISystemConfigure,
                             public gz::sim::ISystemPreUpdate,
                             public gz::sim::ISystemReset
{
  public:
    ~FirmwareSystem() override;
    void Configure(const gz::sim::Entity &entity, const std::shared_ptr<const sdf::Element> &sdf,
                   gz::sim::EntityComponentManager &ecm, gz::sim::EventManager &events) override;
    void PreUpdate(const gz::sim::UpdateInfo &info, gz::sim::EntityComponentManager &ecm) override;
    void Reset(const gz::sim::UpdateInfo &info, gz::sim::EntityComponentManager &ecm) override;

  private:
    static ssize_t UartWrite(void *cookie, const char *buf, size_t size);
    void           Boot();
    void           Tick(double theta, double alpha, double dtheta, double dalpha);
    void           PublishState(double t, double theta, double alpha, double dtheta, double dalpha);
    double         MotorCurrent(double dtheta) const;
    void           OnUartRx(const gz::msgs::StringMsg &msg);
    void           OnButton(const gz::msgs::StringMsg &msg);

    bool           owner_ = false; /* this instance runs the firmware */
    gz::sim::Joint arm_;
    gz::sim::Joint pend_;
    int64_t        startTick_    = 1000; /* automatic START press [ticks], < 0: never */
    uint32_t       publishTicks_ = 10;
    bool           warnedStep_   = false;

    /* simulation state, touched by the simulation thread only */
    Duration             nextTick_{0};
    uint32_t             ticks_      = 0; /* index of the current tick = firmware millis */
    double               vApplied_   = 0.0;
    bool                 bridge_     = false;
    int64_t              startPress_ = -1; /* tick at which a button press began, -1: none */
    int64_t              stopPress_  = -1;
    std::vector<uint8_t> uartBuf_;
    FILE                *uart_     = nullptr;
    FILE                *truthLog_ = nullptr;
    FILE                *uartLog_  = nullptr;

    /* transport: callbacks run on transport threads */
    gz::transport::Node::Publisher statePub_;
    gz::transport::Node::Publisher uartPub_;
    gz::transport::Node::Publisher lcdPub_;
    std::mutex                     rxMutex_;
    std::deque<std::string>        rxQueue_;
    std::atomic<bool>              reqStart_{false};
    std::atomic<bool>              reqStop_{false};
    gz::transport::Node            node_; /* last member: destroyed first, no callback after the queue is gone */
};

FirmwareSystem::~FirmwareSystem()
{
    if (!owner_) {
        return;
    }
    g_sim.uart_out = nullptr;
    if (uart_ != nullptr) {
        std::fclose(uart_);
    }
    if (truthLog_ != nullptr) {
        std::fclose(truthLog_);
    }
    if (uartLog_ != nullptr) {
        std::fclose(uartLog_);
    }
    g_instances.fetch_sub(1);
}

void FirmwareSystem::Configure(const gz::sim::Entity &entity, const std::shared_ptr<const sdf::Element> &sdf,
                               gz::sim::EntityComponentManager &ecm, gz::sim::EventManager & /*events*/)
{
    if (g_instances.fetch_add(1) != 0) {
        g_instances.fetch_sub(1);
        gzerr << "[rip] only one RipFirmwareSystem per process (the firmware uses globals); ignored.\n";
        return;
    }
    owner_ = true;

    const gz::sim::Model model(entity);
    const std::string    armName  = sdf->Get<std::string>("arm_joint", "arm_joint").first;
    const std::string    pendName = sdf->Get<std::string>("pendulum_joint", "pendulum_joint").first;
    arm_                          = gz::sim::Joint(model.JointByName(ecm, armName));
    pend_                         = gz::sim::Joint(model.JointByName(ecm, pendName));
    if (!arm_.Valid(ecm) || !pend_.Valid(ecm)) {
        gzerr << "[rip] joints '" << armName << "' / '" << pendName << "' not found in the model.\n";
        owner_ = false;
        g_instances.fetch_sub(1);
        return;
    }
    for (gz::sim::Joint *j : {&arm_, &pend_}) {
        j->EnablePositionCheck(ecm, true);
        j->EnableVelocityCheck(ecm, true);
    }

    const double startDelay = sdf->Get<double>("start_delay", 1.0).first;
    startTick_              = (startDelay < 0.0) ? -1 : std::llround(startDelay / kTickS);
    const double pubPeriod  = sdf->Get<double>("publish_period", 0.01).first;
    publishTicks_           = static_cast<uint32_t>(std::max(1L, std::lround(pubPeriod / kTickS)));
    const std::string pre   = sdf->Get<std::string>("topic_prefix", "/rip").first;

    const gz::sim::World world(gz::sim::worldEntity(ecm));
    const auto           g = world.Gravity(ecm);
    if (g && std::fabs(g->Z() + SIL_P_G) > 1e-9) {
        gzwarn << "[rip] world gravity " << g->Z() << " differs from params.py g = " << SIL_P_G << "\n";
    }

    /* the simulated UART TX (bsp_sim.c writes to a FILE*) lands in uartBuf_ */
    cookie_io_functions_t io{};
    io.write = &FirmwareSystem::UartWrite;
    uart_    = fopencookie(this, "w", io);
    if (uart_ != nullptr) {
        std::setvbuf(uart_, nullptr, _IONBF, 0);
    }

    if (const char *dir = std::getenv("RIP_GZ_LOG_DIR"); dir != nullptr && *dir != '\0') {
        truthLog_ = std::fopen((std::string(dir) + "/gz_truth.csv").c_str(), "w");
        uartLog_  = std::fopen((std::string(dir) + "/gz_uart.bin").c_str(), "wb");
        if (truthLog_ == nullptr || uartLog_ == nullptr) {
            gzerr << "[rip] cannot write logs in " << dir << "\n";
        } else {
            std::fprintf(truthLog_, "t,theta,alpha,dtheta,dalpha,V,i,bridge\n");
            gzmsg << "[rip] logging to " << dir << "/gz_truth.csv, gz_uart.bin\n";
        }
    }

    statePub_ = node_.Advertise<gz::msgs::Double_V>(pre + "/state");
    uartPub_  = node_.Advertise<gz::msgs::Bytes>(pre + "/uart_tx");
    lcdPub_   = node_.Advertise<gz::msgs::StringMsg>(pre + "/lcd");
    node_.Subscribe(pre + "/uart_rx", &FirmwareSystem::OnUartRx, this);
    node_.Subscribe(pre + "/button", &FirmwareSystem::OnButton, this);

    Boot();
    gzmsg << "[rip] firmware " FW_VERSION_STR " (preset " RIP_PRESET_NAME ") booted; START after "
          << (double)startTick_ * kTickS << " s of sim time. Topics under " << pre << "\n";
}

void FirmwareSystem::Boot()
{
    std::memset(&g_sim, 0, sizeof g_sim);
    g_sim.uart_out     = uart_;
    g_sim.estop_closed = true;
    nextTick_          = Duration{0};
    ticks_             = 0;
    vApplied_          = 0.0;
    bridge_            = false;
    startPress_        = startTick_; /* < 0: never pressed automatically */
    stopPress_         = -1;
    uartBuf_.clear();
    app_init(); /* the firmware boots: arm = 0, pendulum hanging = pi */
}

void FirmwareSystem::Reset(const gz::sim::UpdateInfo & /*info*/, gz::sim::EntityComponentManager & /*ecm*/)
{
    if (!owner_) {
        return;
    }
    {
        const std::lock_guard<std::mutex> lock(rxMutex_);
        rxQueue_.clear();
    }
    reqStart_ = false;
    reqStop_  = false;
    Boot(); /* the joints are back at the initial pose: same as a power cycle */
    gzmsg << "[rip] world reset: firmware rebooted\n";
}

void FirmwareSystem::PreUpdate(const gz::sim::UpdateInfo &info, gz::sim::EntityComponentManager &ecm)
{
    if (!owner_ || info.paused) {
        return;
    }
    if (info.dt > kTick && !warnedStep_) {
        gzwarn << "[rip] physics step " << seconds(info.dt) * 1e3
               << " ms > 1 ms firmware tick: use max_step_size <= 0.001\n";
        warnedStep_ = true;
    }
    /* simTime is the end of the step about to be computed; the joints hold the state at its start.
       Integer nanoseconds: in double, 1.001 s - 1 ms < 1.0 s would shift the tick schedule. */
    const Duration t      = info.simTime - info.dt;
    const double   theta  = first(arm_.Position(ecm));
    const double   dtheta = first(arm_.Velocity(ecm));
    const double   alpha  = first(pend_.Position(ecm)) + M_PI; /* joint 0 = hanging = pi */
    const double   dalpha = first(pend_.Velocity(ecm));

    while (t >= nextTick_) {
        Tick(theta, alpha, dtheta, dalpha);
        nextTick_ += kTick;
    }

    /* motor on the main shaft, eq. (3.46): voltage held between ticks, back-EMF from the current speed */
    const double tau = bridge_ ? (SIL_P_KV * vApplied_ - SIL_P_BE * dtheta) : 0.0;
    arm_.SetForce(ecm, {tau});
}

double FirmwareSystem::MotorCurrent(double dtheta) const
{
    return bridge_ ? (vApplied_ - SIL_P_KE * SIL_P_U * dtheta) / SIL_P_RM : 0.0;
}

void FirmwareSystem::Tick(double theta, double alpha, double dtheta, double dalpha)
{
    const double  t = (double)ticks_ * kTickS;
    const int64_t k = ticks_;
    g_sim.millis    = ticks_;

    /* sensors: encoder counts relative to power-up, wiring direction applied (as sil_main.c) */
    const double res   = 2.0 * M_PI / (double)RIP_ENC_CPR;
    const long   ca    = std::lround(theta / res);
    const long   cp    = std::lround((alpha - M_PI) / res);
    g_sim.enc_arm_raw  = (uint16_t)(int32_t)(BOARD_ENC_ARM_DIR * ca);
    g_sim.enc_pend_raw = (uint16_t)(int32_t)(BOARD_ENC_PEND_DIR * cp);

    /* BTN8982 IS: only the PWM-ing half-bridge reports the current */
    const double raw = std::fmin(std::fabs(MotorCurrent(dtheta)) / kIsLsbAmps, (double)BOARD_ADC_FULL_SCALE);
    g_sim.is_a_raw   = (g_sim.pwm_a > 0) ? (uint16_t)std::lround(raw) : 0;
    g_sim.is_b_raw   = (g_sim.pwm_b > 0) ? (uint16_t)std::lround(raw) : 0;

    /* HMI buttons and UART commands from the transport threads */
    if (reqStart_.exchange(false)) {
        startPress_ = k;
    }
    if (reqStop_.exchange(false)) {
        stopPress_ = k;
    }
    g_sim.btn_start = startPress_ >= 0 && k >= startPress_ && k < startPress_ + kButtonTicks;
    g_sim.btn_stop  = stopPress_ >= 0 && k >= stopPress_ && k < stopPress_ + kButtonTicks;
    {
        const std::lock_guard<std::mutex> lock(rxMutex_);
        while (!rxQueue_.empty()) {
            sim_uart_inject(rxQueue_.front().c_str());
            rxQueue_.pop_front();
        }
    }

    /* firmware: 1 kHz interrupt, then one pass of the main loop */
    g_sim.tick_cb();
    app_background();

    /* actuator: PWM -> motor voltage (hardware polarity applied) */
    bridge_ = g_sim.bridge_en && g_sim.estop_closed;
    vApplied_ =
        bridge_ ? ((double)g_sim.pwm_a - (double)g_sim.pwm_b) / SIM_PWM_PERIOD * BOARD_VBUS_NOMINAL_V * BOARD_MOTOR_DIR
                : 0.0;

    if (truthLog_ != nullptr) {
        std::fprintf(truthLog_, "%.4f,%.7f,%.7f,%.6f,%.6f,%.5f,%.5f,%d\n", t, theta, wrapPi(alpha), dtheta, dalpha,
                     vApplied_, MotorCurrent(dtheta), bridge_ ? 1 : 0);
    }

    ++ticks_;
    if (ticks_ % publishTicks_ == 0u) {
        PublishState(t, theta, alpha, dtheta, dalpha);
        if (!uartBuf_.empty()) {
            gz::msgs::Bytes m;
            m.set_data(std::string(reinterpret_cast<const char *>(uartBuf_.data()), uartBuf_.size()));
            uartPub_.Publish(m);
            uartBuf_.clear();
        }
    }
    if (ticks_ % kLcdTicks == 0u) {
        gz::msgs::StringMsg m;
        m.set_data(std::string(g_sim.lcd[0]) + "\n" + g_sim.lcd[1]);
        lcdPub_.Publish(m);
    }
}

void FirmwareSystem::PublishState(double t, double theta, double alpha, double dtheta, double dalpha)
{
    app_status_t st;
    app_get_status(&st);
    const double mode   = (st.state == APP_ST_RUN) ? (st.openloop ? 2.0 : (double)st.mode) : 255.0;
    const double energy = 0.5 * SIL_P_JP0 * dalpha * dalpha + SIL_P_MP * SIL_P_G * SIL_P_LP * (std::cos(alpha) - 1.0);

    double v[ST_COUNT];
    v[ST_T]            = t;
    v[ST_THETA]        = theta;
    v[ST_ALPHA]        = wrapPi(alpha);
    v[ST_DTHETA]       = dtheta;
    v[ST_DALPHA]       = dalpha;
    v[ST_VOLTAGE]      = vApplied_;
    v[ST_CURRENT]      = MotorCurrent(dtheta);
    v[ST_ENERGY]       = energy;
    v[ST_APP_STATE]    = (double)st.state;
    v[ST_MODE]         = mode;
    v[ST_FAULTS]       = (double)st.faults;
    v[ST_CURRENT_MEAS] = (double)st.current;
    v[ST_ENERGY_EST]   = (double)st.energy;

    gz::msgs::Double_V m;
    for (double x : v) {
        m.add_data(x);
    }
    statePub_.Publish(m);
}

ssize_t FirmwareSystem::UartWrite(void *cookie, const char *buf, size_t size)
{
    auto *self = static_cast<FirmwareSystem *>(cookie);
    self->uartBuf_.insert(self->uartBuf_.end(), buf, buf + size);
    if (self->uartLog_ != nullptr) {
        std::fwrite(buf, 1, size, self->uartLog_);
    }
    return static_cast<ssize_t>(size);
}

void FirmwareSystem::OnUartRx(const gz::msgs::StringMsg &msg)
{
    std::string line = msg.data();
    if (line.empty() || line.back() != '\n') {
        line += '\n';
    }
    const std::lock_guard<std::mutex> lock(rxMutex_);
    rxQueue_.push_back(line);
}

void FirmwareSystem::OnButton(const gz::msgs::StringMsg &msg)
{
    if (msg.data() == "start") {
        reqStart_ = true;
    } else if (msg.data() == "stop") {
        reqStop_ = true;
    } else {
        gzwarn << "[rip] unknown button '" << msg.data() << "' (use start / stop)\n";
    }
}

} // namespace rip

GZ_ADD_PLUGIN(rip::FirmwareSystem, gz::sim::System, gz::sim::ISystemConfigure, gz::sim::ISystemPreUpdate,
              gz::sim::ISystemReset)
