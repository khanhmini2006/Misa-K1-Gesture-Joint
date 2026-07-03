#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <fstream>
#include <iostream>
#include <thread>
#include <vector>

#include <booster/idl/b1/FallDownState.h>
#include <booster/idl/b1/LowCmd.h>
#include <booster/idl/b1/LowState.h>
#include <booster/idl/b1/MotorCmd.h>
#include <booster/robot/b1/b1_loco_client.hpp>
#include <booster/robot/b1/b1_api_const.hpp>
#include <booster/robot/channel/channel_publisher.hpp>
#include <booster/robot/channel/channel_subscriber.hpp>
#include <booster/third_party/nlohmann_json/json.hpp>

using namespace booster::robot::b1;
using json = nlohmann::json;

static volatile sig_atomic_t g_stop_requested = 0;
static void on_signal(int) { g_stop_requested = 1; }

// Fall-down monitor — independent from the DDS write-failure check below,
// which only catches network loss, not a physical fall.
// std::atomic<bool> (not sig_atomic_t): these handlers run on a DDS callback
// thread, not on main()'s thread or inside a signal handler, so this is
// cross-thread communication — sig_atomic_t has no inter-thread visibility
// or memory-ordering guarantee.
static std::atomic<bool> g_fall_detected{false};
static void OnFallDown(const void* msg) {
    auto* s = static_cast<const booster_interface::msg::FallDownState*>(msg);
    auto state = s->fall_down_state();
    if (state == booster_interface::msg::IS_FALLING ||
        state == booster_interface::msg::HAS_FALLEN) {
        g_fall_detected = true;
    }
}

// Overheat monitor on the 8 arm joints (motor_state_parallel indices 2-9).
static std::atomic<bool> g_overheat_detected{false};
static const std::array<int, 8> kArmMotorIdx = {2, 3, 4, 5, 6, 7, 8, 9};
static const float kOverheatStopC = 65.f;  // matches GESTURE_TEMP_STOP in rules/gesture-safety.md
static void OnLowState(const void* msg) {
    auto* s = static_cast<const booster_interface::msg::LowState*>(msg);
    const auto& motors = s->motor_state_parallel();
    for (int idx : kArmMotorIdx) {
        if (idx < static_cast<int>(motors.size()) &&
            motors[idx].temperature() >= kOverheatStopC) {
            g_overheat_detected = true;
            return;
        }
    }
}

struct JointLimits { float min, max; };
static const std::array<JointLimits, 8> kArmLimits = {{
    {-3.32f,  1.22f},  // l_shoulder_pitch
    {-1.74f,  1.57f},  // l_shoulder_roll
    {-2.27f,  2.27f},  // l_elbow_pitch
    {-2.44f,  0.00f},  // l_elbow_yaw
    {-3.32f,  1.22f},  // r_shoulder_pitch
    {-1.57f,  1.74f},  // r_shoulder_roll
    {-2.27f,  2.27f},  // r_elbow_pitch
    { 0.00f,  2.44f},  // r_elbow_yaw
}};

static const std::array<JointIndexK1, 8> kArmJoints = {{
    JointIndexK1::kLeftShoulderPitch,  JointIndexK1::kLeftShoulderRoll,
    JointIndexK1::kLeftElbowPitch,     JointIndexK1::kLeftElbowYaw,
    JointIndexK1::kRightShoulderPitch, JointIndexK1::kRightShoulderRoll,
    JointIndexK1::kRightElbowPitch,    JointIndexK1::kRightElbowYaw,
}};

static const char* kJointNames[] = {
    "l_shoulder_pitch", "l_shoulder_roll", "l_elbow_pitch", "l_elbow_yaw",
    "r_shoulder_pitch", "r_shoulder_roll", "r_elbow_pitch", "r_elbow_yaw",
};

struct GestureFrame {
    double t;
    std::array<float, 8> angles;
};

std::vector<GestureFrame> LoadGesture(const std::string& path) {
    std::ifstream f(path);
    if (!f.is_open()) throw std::runtime_error("Cannot open: " + path);
    json j = json::parse(f);
    std::vector<GestureFrame> frames;
    for (const auto& jf : j["frames"]) {
        GestureFrame fr;
        fr.t = jf["t"].get<double>();
        for (int i = 0; i < 8; ++i) {
            float v = jf["angles"][kJointNames[i]].get<float>();
            fr.angles[i] = std::clamp(v, kArmLimits[i].min, kArmLimits[i].max);
        }
        frames.push_back(fr);
    }
    std::cout << "[INFO] Loaded " << frames.size() << " frames, duration="
              << j["metadata"]["duration_s"] << "s\n";
    return frames;
}

std::array<float, 8> Interpolate(const GestureFrame& a, const GestureFrame& b, double t) {
    if (b.t <= a.t) return a.angles;
    float alpha = std::clamp(static_cast<float>((t - a.t) / (b.t - a.t)), 0.f, 1.f);
    std::array<float, 8> result;
    for (int i = 0; i < 8; ++i) {
        result[i] = a.angles[i] + (b.angles[i] - a.angles[i]) * alpha;
    }
    return result;
}

// Per-joint base PD gains — tuned for K1 arm inertia differences
// Higher kp for shoulder (heavier), lower for elbow (lighter)
static const std::array<float, 8> kBaseKp = {{
    60.f,  // l_shoulder_pitch — highest inertia
    50.f,  // l_shoulder_roll
    35.f,  // l_elbow_pitch  — medium
    30.f,  // l_elbow_yaw    — lowest
    60.f,  // r_shoulder_pitch
    50.f,  // r_shoulder_roll
    35.f,  // r_elbow_pitch
    30.f,  // r_elbow_yaw
}};
static const std::array<float, 8> kBaseKd = {{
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

// Per-joint velocity limits (gesture-safety.md): shoulder 1.5, elbow 2.0 rad/s
static const std::array<float, 8> kMaxJointVelocity = {{
    1.5f,  // l_shoulder_pitch
    1.5f,  // l_shoulder_roll
    2.0f,  // l_elbow_pitch
    2.0f,  // l_elbow_yaw
    1.5f,  // r_shoulder_pitch
    1.5f,  // r_shoulder_roll
    2.0f,  // r_elbow_pitch
    2.0f,  // r_elbow_yaw
}};

// Clamp target position delta to per-joint velocity limit each 20ms step
inline std::array<float, 8> ClampVelocity(
    const std::array<float, 8>& target,
    std::array<float, 8>& current,
    float dt)
{
    std::array<float, 8> result;
    for (int j = 0; j < 8; ++j) {
        float max_delta = kMaxJointVelocity[j] * dt;
        float delta = std::clamp(target[j] - current[j], -max_delta, max_delta);
        result[j] = current[j] + delta;
        current[j] = result[j];
    }
    return result;
}

bool PublishCmd(
    booster::robot::ChannelPublisherPtr<booster_interface::msg::LowCmd>& pub,
    booster_interface::msg::LowCmd& msg,
    const std::array<float, 8>& angles,
    const std::array<float, 8>& dq_ff,
    float kp, float kd, float weight)
{
    for (int j = 0; j < 8; ++j) {
        int idx = static_cast<int>(kArmJoints[j]);
        msg.motor_cmd().at(idx).q(angles[j]);
        msg.motor_cmd().at(idx).dq(dq_ff[j]);
        msg.motor_cmd().at(idx).tau(0.f);
        msg.motor_cmd().at(idx).kp(std::clamp(kp, 5.f, 200.f));
        msg.motor_cmd().at(idx).kd(std::clamp(kd, 0.5f, 50.f));
        msg.motor_cmd().at(idx).weight(weight);
    }
    return pub->Write(&msg);
}

bool PublishCmdAdaptive(
    booster::robot::ChannelPublisherPtr<booster_interface::msg::LowCmd>& pub,
    booster_interface::msg::LowCmd& msg,
    const std::array<float, 8>& angles,
    const std::array<float, 8>& dq_ff,
    float weight)
{
    for (int j = 0; j < 8; ++j) {
        float vel = std::abs(dq_ff[j]);
        int idx = static_cast<int>(kArmJoints[j]);
        msg.motor_cmd().at(idx).q(angles[j]);
        msg.motor_cmd().at(idx).dq(dq_ff[j]);
        msg.motor_cmd().at(idx).tau(0.f);
        msg.motor_cmd().at(idx).kp(AdaptiveKp(j, vel));
        msg.motor_cmd().at(idx).kd(AdaptiveKd(j, vel));
        msg.motor_cmd().at(idx).weight(weight);
    }
    return pub->Write(&msg);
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
    int32_t get_ret = loco_client.GetMode(mode_resp);
    if (get_ret != 0) {
        std::cerr << "[ERROR] GetMode failed, ret=" << get_ret << "\n";
        return -1;
    }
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

    booster::robot::ChannelSubscriber<booster_interface::msg::FallDownState>
        fall_sub(booster::robot::b1::kTopicFallDown, OnFallDown);
    fall_sub.InitChannel();

    booster::robot::ChannelSubscriber<booster_interface::msg::LowState>
        lowstate_sub(booster::robot::b1::kTopicLowState, OnLowState);
    lowstate_sub.InitChannel();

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
    const std::array<float, 8> kZeroDq = {};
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

    // Track current commanded position for per-step velocity clamping
    std::array<float, 8> current_angles = frames[0].angles;
    int write_fail_count = 0;

    while (true) {
        if (g_stop_requested || g_fall_detected || g_overheat_detected) {
            if (g_fall_detected) {
                std::cout << "[SAFETY] Fall detected — aborting playback.\n";
            } else if (g_overheat_detected) {
                std::cout << "[SAFETY] Arm motor overheat (>= " << kOverheatStopC
                           << "C) — aborting playback.\n";
            } else {
                std::cout << "[INFO] Stop requested — ending playback early.\n";
            }
            break;
        }
        double elapsed = std::chrono::duration<double>(
            std::chrono::steady_clock::now() - playback_start).count();

        if (elapsed >= frames.back().t) break;

        while (fi + 1 < frames.size() - 1 && frames[fi + 1].t <= elapsed) {
            ++fi;
        }

        std::array<float, 8> target_angles;
        if (fi + 1 < frames.size()) {
            target_angles = Interpolate(frames[fi], frames[fi + 1], elapsed);
        } else {
            target_angles = frames.back().angles;
        }

        // ClampVelocity mutates current_angles to match its return value, so the
        // pre-call value must be snapshotted here — diffing against current_angles
        // after the call would always yield zero.
        std::array<float, 8> prev_angles = current_angles;
        std::array<float, 8> cmd_angles = ClampVelocity(target_angles, current_angles, kControlDt);

        // Compute dq_ff from clamped delta (not raw frame velocity) so feedforward
        // matches the actually-commanded motion — avoids PD mismatch at firmware level
        std::array<float, 8> dq_ff;
        for (int j = 0; j < 8; ++j) {
            dq_ff[j] = (cmd_angles[j] - prev_angles[j]) / kControlDt;
        }

        bool ok = PublishCmdAdaptive(pub, msg, cmd_angles, dq_ff, 1.f);
        if (!ok) {
            if (++write_fail_count >= 5) {
                std::cerr << "[ERROR] DDS write failed " << write_fail_count
                          << " times — aborting.\n";
                break;
            }
        } else {
            write_fail_count = 0;
        }
        std::this_thread::sleep_for(kSleep);
    }
    std::cout << "[INFO] Playback done.\n";

    // Converge current_angles to the trajectory's final position under velocity
    // clamp before ramp-out. Phase 2's exit check runs before that iteration's
    // clamp/publish, so current_angles can still lag frames.back().angles when
    // the loop exits — without this step, Phase 3 would command
    // frames.back().angles directly at full weight, producing exactly the
    // sudden jump ClampVelocity exists to prevent.
    // Cap sized to the worst-case single-joint traversal at its own velocity
    // limit across the full URDF range (~3.0s for shoulder_pitch), plus margin.
    const int kConvergeSteps = static_cast<int>(4.0f / kControlDt);
    bool converged = false;
    int converge_step = 0;
    for (; converge_step < kConvergeSteps && !g_stop_requested &&
           !g_fall_detected && !g_overheat_detected; ++converge_step) {
        converged = true;
        for (int j = 0; j < 8; ++j) {
            if (std::abs(frames.back().angles[j] - current_angles[j]) > 1e-4f) {
                converged = false;
                break;
            }
        }
        if (converged) break;

        std::array<float, 8> prev_angles = current_angles;
        std::array<float, 8> cmd_angles =
            ClampVelocity(frames.back().angles, current_angles, kControlDt);
        std::array<float, 8> dq_ff;
        for (int j = 0; j < 8; ++j) {
            dq_ff[j] = (cmd_angles[j] - prev_angles[j]) / kControlDt;
        }
        PublishCmdAdaptive(pub, msg, cmd_angles, dq_ff, 1.f);
        std::this_thread::sleep_for(kSleep);
    }
    if (!converged && !g_stop_requested && !g_fall_detected && !g_overheat_detected) {
        std::cerr << "[WARN] Convergence to final pose incomplete after "
                   << converge_step * kControlDt << "s — Phase 3 will jump the "
                   << "remaining delta.\n";
    }

    // Phase 3: smooth exit — weight→0 to release arm control
    bool safety_fault = g_fall_detected || g_overheat_detected;
    float exit_duration = (g_stop_requested || safety_fault) ? 0.5f : 2.0f;
    std::cout << "[INFO] Phase 3: releasing arm control (" << exit_duration << "s)...\n";
    const int kExitSteps = static_cast<int>(exit_duration / kControlDt);
    const std::array<float, 8> kZeroDqExit = {};
    // On a safety fault, ramp out from wherever the arm currently is
    // (current_angles) rather than pulling it toward the trajectory's final
    // pose — continuing motion toward frames.back() while falling or
    // overheated is the opposite of what should happen.
    const std::array<float, 8>& exit_target = safety_fault ? current_angles : frames.back().angles;
    for (int i = 0; i < kExitSteps; ++i) {
        float weight = 1.f - static_cast<float>(i) / kExitSteps;
        PublishCmd(pub, msg, exit_target, kZeroDqExit, kBaseKp[0], kBaseKd[0], weight);
        std::this_thread::sleep_for(kSleep);
    }

    // ScopeGuard destructor runs here — always:
    //   1. UpperBodyCustomControl(false)
    //   2. Restore original mode (if we switched it)
    std::cout << "[INFO] Done. ScopeGuard restoring system control.\n";
    return 0;
}
