#include <array>
#include <chrono>
#include <cmath>
#include <csignal>
#include <fstream>
#include <iostream>
#include <thread>
#include <vector>

#include <booster/idl/b1/LowCmd.h>
#include <booster/idl/b1/MotorCmd.h>
#include <booster/robot/b1/b1_loco_client.hpp>
#include <booster/robot/b1/b1_api_const.hpp>
#include <booster/robot/channel/channel_publisher.hpp>
#include <booster/third_party/nlohmann_json/json.hpp>

using namespace booster::robot::b1;
using json = nlohmann::json;

static volatile sig_atomic_t g_stop_requested = 0;
static void on_signal(int) { g_stop_requested = 1; }

struct JointLimits { float min, max; };
static const std::array<JointLimits, 10> kArmLimits = {{
    {-1.00f,  1.00f},  // head_yaw
    {-0.35f,  0.86f},  // head_pitch
    {-3.14f,  3.14f},  // l_shoulder_pitch
    {-1.57f,  1.57f},  // l_shoulder_roll
    {-2.79f,  2.79f},  // l_elbow_pitch
    {-1.57f,  1.57f},  // l_elbow_yaw
    {-3.14f,  3.14f},  // r_shoulder_pitch
    {-1.57f,  1.57f},  // r_shoulder_roll
    {-2.79f,  2.79f},  // r_elbow_pitch
    {-1.57f,  1.57f},  // r_elbow_yaw
}};

static const std::array<JointIndexK1, 10> kArmJoints = {{
    JointIndexK1::kHeadYaw,           JointIndexK1::kHeadPitch,
    JointIndexK1::kLeftShoulderPitch,  JointIndexK1::kLeftShoulderRoll,
    JointIndexK1::kLeftElbowPitch,     JointIndexK1::kLeftElbowYaw,
    JointIndexK1::kRightShoulderPitch, JointIndexK1::kRightShoulderRoll,
    JointIndexK1::kRightElbowPitch,    JointIndexK1::kRightElbowYaw,
}};

static const char* kJointNames[] = {
    "head_yaw", "head_pitch",
    "l_shoulder_pitch", "l_shoulder_roll", "l_elbow_pitch", "l_elbow_yaw",
    "r_shoulder_pitch", "r_shoulder_roll", "r_elbow_pitch", "r_elbow_yaw",
};

struct GestureFrame {
    double t;
    std::array<float, 10> angles;
};

std::vector<GestureFrame> LoadGesture(const std::string& path) {
    std::ifstream f(path);
    if (!f.is_open()) throw std::runtime_error("Cannot open: " + path);
    json j = json::parse(f);
    std::vector<GestureFrame> frames;
    for (const auto& jf : j["frames"]) {
        GestureFrame fr;
        fr.t = jf["t"].get<double>();
        for (int i = 0; i < 10; ++i) {
            float v = jf["angles"][kJointNames[i]].get<float>();
            fr.angles[i] = std::clamp(v, kArmLimits[i].min, kArmLimits[i].max);
        }
        frames.push_back(fr);
    }
    std::cout << "[INFO] Loaded " << frames.size() << " frames, duration="
              << j["metadata"]["duration_s"] << "s\n";
    return frames;
}

// Compute velocity from two adjacent frames (rad/s)
std::array<float, 10> CalcVelocity(const GestureFrame& a, const GestureFrame& b) {
    std::array<float, 10> dq;
    float dt = static_cast<float>(b.t - a.t);
    if (dt <= 0.f) { dq.fill(0.f); return dq; }
    for (int i = 0; i < 10; ++i) {
        dq[i] = std::clamp((b.angles[i] - a.angles[i]) / dt,
                           -3.0f, 3.0f);  // cap at 3 rad/s (safe)
    }
    return dq;
}

// FIX 1: Linear interpolate between two frames
std::array<float, 10> Interpolate(const GestureFrame& a, const GestureFrame& b, double t) {
    if (b.t <= a.t) return a.angles;
    float alpha = std::clamp(static_cast<float>((t - a.t) / (b.t - a.t)), 0.f, 1.f);
    std::array<float, 10> result;
    for (int i = 0; i < 10; ++i) {
        result[i] = a.angles[i] + (b.angles[i] - a.angles[i]) * alpha;
    }
    return result;
}

// Per-joint base PD gains — tuned for K1 arm inertia differences
// Higher kp for shoulder (heavier), lower for elbow (lighter)
static const std::array<float, 10> kBaseKp = {{
    25.f,  // head_yaw  — lightest inertia
    25.f,  // head_pitch
    60.f,  // l_shoulder_pitch — highest inertia
    50.f,  // l_shoulder_roll
    35.f,  // l_elbow_pitch  — medium
    30.f,  // l_elbow_yaw    — lowest
    60.f,  // r_shoulder_pitch
    50.f,  // r_shoulder_roll
    35.f,  // r_elbow_pitch
    30.f,  // r_elbow_yaw
}};
static const std::array<float, 10> kBaseKd = {{
    2.f, 3.f,  // head
    5.f, 4.f, 3.f, 2.f,  // left arm
    5.f, 4.f, 3.f, 2.f,  // right arm
}};

// Velocity-adaptive PD: lower kp + higher kd at high speed → less overshoot, more damping
inline float AdaptiveKp(int joint, float abs_vel) {
    return std::clamp(kBaseKp[joint] / (1.f + 2.f * abs_vel), 8.f, 150.f);
}
inline float AdaptiveKd(int joint, float abs_vel) {
    return std::clamp(kBaseKd[joint] * (1.f + 1.f * abs_vel), 1.f, 30.f);
}

void PublishCmd(
    booster::robot::ChannelPublisherPtr<booster_interface::msg::LowCmd>& pub,
    booster_interface::msg::LowCmd& msg,
    const std::array<float, 10>& angles,
    const std::array<float, 10>& dq_ff,
    float kp, float kd, float weight)
{
    for (int j = 0; j < 10; ++j) {
        int idx = static_cast<int>(kArmJoints[j]);
        msg.motor_cmd().at(idx).q(angles[j]);
        msg.motor_cmd().at(idx).dq(dq_ff[j]);
        msg.motor_cmd().at(idx).tau(0.f);
        msg.motor_cmd().at(idx).kp(std::clamp(kp, 5.f, 200.f));
        msg.motor_cmd().at(idx).kd(std::clamp(kd, 0.5f, 50.f));
        msg.motor_cmd().at(idx).weight(weight);
    }
    pub->Write(&msg);
}

void PublishCmdAdaptive(
    booster::robot::ChannelPublisherPtr<booster_interface::msg::LowCmd>& pub,
    booster_interface::msg::LowCmd& msg,
    const std::array<float, 10>& angles,
    const std::array<float, 10>& dq_ff,
    float weight)
{
    for (int j = 0; j < 10; ++j) {
        float vel = std::abs(dq_ff[j]);
        int idx = static_cast<int>(kArmJoints[j]);
        msg.motor_cmd().at(idx).q(angles[j]);
        msg.motor_cmd().at(idx).dq(dq_ff[j]);
        msg.motor_cmd().at(idx).tau(0.f);
        msg.motor_cmd().at(idx).kp(AdaptiveKp(j, vel));
        msg.motor_cmd().at(idx).kd(AdaptiveKd(j, vel));
        msg.motor_cmd().at(idx).weight(weight);
    }
    pub->Write(&msg);
}

int main(int argc, char const* argv[]) {
    if (argc < 3) {
        std::cout << "Usage: " << argv[0] << " <networkInterface> <gesture.json>\n";
        return -1;
    }

    signal(SIGTERM, on_signal);
    signal(SIGINT, on_signal);

    std::vector<GestureFrame> frames = LoadGesture(argv[2]);
    if (frames.empty()) {
        std::cerr << "[ERROR] No frames loaded\n";
        return -1;
    }

    booster::robot::ChannelFactory::Instance()->Init(0, argv[1]);

    booster::robot::b1::B1LocoClient loco_client;
    loco_client.Init();
    std::this_thread::sleep_for(std::chrono::milliseconds(500));

    // Save original mode for restore on exit
    booster::robot::b1::GetModeResponse mode_resp;
    loco_client.GetMode(mode_resp);
    auto original_mode = mode_resp.mode_;
    std::cout << "[INFO] Current mode: " << static_cast<int>(original_mode) << "\n";

    if (original_mode == booster::robot::RobotMode::kDamping) {
        std::cerr << "[ERROR] Robot is in kDamping — cannot proceed safely.\n";
        return -1;
    }

    if (original_mode != booster::robot::RobotMode::kWalking) {
        std::cout << "[INFO] Switching to kWalking...\n";
        int sw = loco_client.ChangeMode(booster::robot::RobotMode::kWalking);
        if (sw != 0) {
            std::cerr << "[ERROR] ChangeMode(kWalking) failed ret=" << sw << "\n";
            return -1;
        }
        std::this_thread::sleep_for(std::chrono::seconds(2));
    }

    int ret = loco_client.UpperBodyCustomControl(true);
    std::cout << "[INFO] UpperBodyCustomControl(true) ret=" << ret << "\n";
    if (ret != 0) {
        std::cerr << "[ERROR] Failed to enable arm control.\n";
        return -1;
    }

    // RAII guard: always disable custom control and restore mode on scope exit
    struct ScopeGuard {
        booster::robot::b1::B1LocoClient* client;
        booster::robot::RobotMode orig_mode;
        bool did_switch_mode;
        ~ScopeGuard() {
            client->UpperBodyCustomControl(false);
            std::cout << "[INFO] UpperBodyCustomControl(false) — arm control returned to daemon.\n";
            if (did_switch_mode) {
                client->ChangeMode(orig_mode);
                std::cout << "[INFO] Restored original mode: " << static_cast<int>(orig_mode) << "\n";
            }
        }
    };
    ScopeGuard guard{&loco_client, original_mode, original_mode != booster::robot::RobotMode::kWalking};

    std::this_thread::sleep_for(std::chrono::milliseconds(500));

    booster::robot::ChannelPublisherPtr<booster_interface::msg::LowCmd> pub;
    pub.reset(new booster::robot::ChannelPublisher<booster_interface::msg::LowCmd>(
        std::string(kTopicJointCtrl)));
    pub->InitChannel();

    booster_interface::msg::LowCmd msg;
    for (size_t i = 0; i < kJointCntK1; ++i) {
        msg.motor_cmd().push_back(booster_interface::msg::MotorCmd{});
    }

    const float kControlDt = 0.02f;
    const auto kSleep = std::chrono::milliseconds(20);

    // Phase 1: hold first frame position, ramp weight 0→0.5 over 1.5s
    // Use base kp/kd — velocity is zero so adaptive gains = base
    std::cout << "[INFO] Phase 1: ramping arm control (1.5s)...\n";
    const int kInitSteps = static_cast<int>(1.5f / kControlDt);
    const std::array<float, 10> kZeroDq = {};
    for (int i = 0; i < kInitSteps && !g_stop_requested; ++i) {
        float weight = std::min(static_cast<float>(i) / kInitSteps * 0.5f, 0.5f);
        PublishCmd(pub, msg, frames[0].angles, kZeroDq, kBaseKp[0], kBaseKd[0], weight);
        std::this_thread::sleep_for(kSleep);
    }

    if (!g_stop_requested) {
        std::cout << "[INFO] At start position. Press ENTER to start playback...\n";
        std::cin.get();
    }

    // Phase 2: playback with interpolation + feedforward velocity
    std::cout << "[INFO] Phase 2: playing gesture...\n";
    const auto playback_start = std::chrono::steady_clock::now();
    size_t fi = 0;

    while (true) {
        if (g_stop_requested) {
            std::cout << "[INFO] Stop requested — ending playback early.\n";
            break;
        }
        double elapsed = std::chrono::duration<double>(
            std::chrono::steady_clock::now() - playback_start).count();

        if (elapsed >= frames.back().t) break;

        while (fi + 1 < frames.size() - 1 && frames[fi + 1].t <= elapsed) {
            ++fi;
        }

        std::array<float, 10> angles;
        std::array<float, 10> dq_ff;
        if (fi + 1 < frames.size()) {
            angles = Interpolate(frames[fi], frames[fi + 1], elapsed);
            dq_ff  = CalcVelocity(frames[fi], frames[fi + 1]);
        } else {
            angles = frames.back().angles;
            dq_ff.fill(0.f);
        }

        PublishCmdAdaptive(pub, msg, angles, dq_ff, 1.f);
        std::this_thread::sleep_for(kSleep);
    }
    std::cout << "[INFO] Playback done.\n";

    // Phase 3: smooth exit — weight→0 to release arm control
    float exit_duration = g_stop_requested ? 0.5f : 2.0f;
    std::cout << "[INFO] Phase 3: releasing arm control (" << exit_duration << "s)...\n";
    const int kExitSteps = static_cast<int>(exit_duration / kControlDt);
    const std::array<float, 10> kZeroDqExit = {};
    for (int i = 0; i < kExitSteps; ++i) {
        float weight = 1.f - static_cast<float>(i) / kExitSteps;
        PublishCmd(pub, msg, frames.back().angles, kZeroDqExit, kBaseKp[0], kBaseKd[0], weight);
        std::this_thread::sleep_for(kSleep);
    }

    // ScopeGuard destructor runs here — always:
    //   1. UpperBodyCustomControl(false)
    //   2. Restore original mode (if we switched it)
    std::cout << "[INFO] Done. ScopeGuard restoring system control.\n";
    return 0;
}
