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

static std::atomic<bool> g_fall_detected{false};
static void OnFallDown(const void* msg) {
    auto* s = static_cast<const booster_interface::msg::FallDownState*>(msg);
    auto state = s->fall_down_state();
    if (state == booster_interface::msg::IS_FALLING ||
        state == booster_interface::msg::HAS_FALLEN) {
        g_fall_detected = true;
    }
}

static std::atomic<bool> g_overheat_detected{false};
static const std::array<int, 8> kArmMotorIdx = {2, 3, 4, 5, 6, 7, 8, 9};
static const float kOverheatStopC = 65.f;
static std::array<float, 8> g_current_angles{};
static std::atomic<bool> g_angles_valid{false};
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
    for (int i = 0; i < 8; ++i) {
        int idx = kArmMotorIdx[i];
        if (idx < static_cast<int>(motors.size())) {
            g_current_angles[i] = motors[idx].q();
        }
    }
    g_angles_valid = true;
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
            fr.angles[i] = std::clamp(v,
                kArmLimits[i].min + 0.05f,
                kArmLimits[i].max - 0.05f);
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

static const std::array<float, 8> kBaseKp = {{
    60.f, 50.f, 35.f, 30.f,
    60.f, 50.f, 35.f, 30.f,
}};
static const std::array<float, 8> kBaseKd = {{
    5.f, 4.f, 3.f, 2.f,
    5.f, 4.f, 3.f, 2.f,
}};

inline float AdaptiveKp(int joint, float abs_vel) {
    return std::clamp(kBaseKp[joint] / (1.f + 2.f * abs_vel), 8.f, 150.f);
}
inline float AdaptiveKd(int joint, float abs_vel) {
    return std::clamp(kBaseKd[joint] * (1.f + 1.f * abs_vel), 1.f, 30.f);
}

// Cubic smoothstep: w(0)=0, w(1)=1, w'(0)=0, w'(1)=0
inline float CubicSmoothStep(float s) {
    return 3.f * s * s - 2.f * s * s * s;
}

void SaveSnapshot(const char* path, const std::array<float, 8>& angles) {
    std::ofstream f(path, std::ios::binary);
    f.write(reinterpret_cast<const char*>(angles.data()), 8 * sizeof(float));
}

static const std::array<float, 8> kMaxJointVelocity = {{
    1.5f, 1.5f, 2.0f, 2.0f,
    1.5f, 1.5f, 2.0f, 2.0f,
}};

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

// ─── Phase helpers ────────────────────────────────────────────────
static const float kControlDt = 0.02f;
static const auto kSleep = std::chrono::milliseconds(20);
static const std::array<float, 8> kZeroDq = {};

bool RunPhase1(
    booster::robot::ChannelPublisherPtr<booster_interface::msg::LowCmd>& pub,
    booster_interface::msg::LowCmd& msg,
    const std::array<float, 8>& start_angles,
    const std::array<float, 8>& target_angles)
{
    const int kSteps = static_cast<int>(1.5f / kControlDt);
    for (int i = 0; i < kSteps && !g_stop_requested; ++i) {
        float s = static_cast<float>(i) / kSteps;
        float w_pos = CubicSmoothStep(s);
        float weight = s;  // ramp 0→1.0 over phase
        std::array<float, 8> cmd;
        for (int j = 0; j < 8; ++j) {
            cmd[j] = start_angles[j] + w_pos * (target_angles[j] - start_angles[j]);
        }
        PublishCmd(pub, msg, cmd, kZeroDq, kBaseKp[0], kBaseKd[0], weight);
        std::this_thread::sleep_for(kSleep);
    }
    return !g_stop_requested;
}

bool RunPhase2(
    booster::robot::ChannelPublisherPtr<booster_interface::msg::LowCmd>& pub,
    booster_interface::msg::LowCmd& msg,
    const std::vector<GestureFrame>& frames,
    std::array<float, 8>& current_angles)
{
    std::cout << "[INFO] Phase 2: playing gesture...\n";
    const auto playback_start = std::chrono::steady_clock::now();
    size_t fi = 0;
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

        std::array<float, 8> prev_angles = current_angles;
        std::array<float, 8> cmd_angles = ClampVelocity(target_angles, current_angles, kControlDt);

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
    return !g_stop_requested && !g_fall_detected && !g_overheat_detected;
}

void RunPhase3(
    booster::robot::ChannelPublisherPtr<booster_interface::msg::LowCmd>& pub,
    booster_interface::msg::LowCmd& msg,
    const std::array<float, 8>& exit_start,
    const std::array<float, 8>& exit_target,
    float exit_duration,
    bool use_cubic,
    bool hold_weight)
{
    std::cout << "[INFO] Phase 3: releasing arm control (" << exit_duration << "s)...\n";
    const int kSteps = static_cast<int>(exit_duration / kControlDt);
    for (int i = 0; i < kSteps; ++i) {
        float s = static_cast<float>(i) / kSteps;
        if (use_cubic) {
            float w_pos = CubicSmoothStep(s);
            float weight = hold_weight ? 1.f : (1.f - CubicSmoothStep(s));
            std::array<float, 8> cmd;
            for (int j = 0; j < 8; ++j) {
                cmd[j] = exit_start[j] + w_pos * (exit_target[j] - exit_start[j]);
            }
            PublishCmd(pub, msg, cmd, kZeroDq, kBaseKp[0], kBaseKd[0], weight);
        } else {
            float weight = 1.f - static_cast<float>(i) / kSteps;
            PublishCmd(pub, msg, exit_target, kZeroDq, kBaseKp[0], kBaseKd[0], weight);
        }
        std::this_thread::sleep_for(kSleep);
    }
    if (hold_weight) {
        const int kRelease = static_cast<int>(0.3f / kControlDt);
        for (int i = 0; i < kRelease; ++i) {
            float weight = 1.f - static_cast<float>(i) / kRelease;
            PublishCmd(pub, msg, exit_target, kZeroDq, kBaseKp[0], kBaseKd[0], weight);
            std::this_thread::sleep_for(kSleep);
        }
    }
}

int main(int argc, char const* argv[]) {
    if (argc < 2) {
        std::cout << "Usage: " << argv[0] << " <networkInterface>\n"
                  << "  Daemon mode — reads commands from stdin:\n"
                  << "    play <gesture.json>\n"
                  << "    home\n"
                  << "    stop\n";
        return -1;
    }

    signal(SIGTERM, on_signal);
    signal(SIGINT, on_signal);

    booster::robot::ChannelFactory::Instance()->Init(0, argv[1]);

    booster::robot::b1::B1LocoClient loco_client;
    loco_client.Init();
    std::this_thread::sleep_for(std::chrono::milliseconds(500));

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

    // Wait for first valid joint reading
    std::cout << "[INFO] Waiting for joint state reading...\n";
    while (!g_angles_valid && !g_stop_requested) {
        std::this_thread::sleep_for(kSleep);
    }
    if (g_stop_requested) return 0;

    std::array<float, 8> theta_home = g_current_angles;
    SaveSnapshot("/tmp/gesture_home.bin", theta_home);
    std::cout << "[INFO] theta_home snapshot: l_sh_p=" << theta_home[0]
              << " l_sh_r=" << theta_home[1]
              << " l_el_p=" << theta_home[2]
              << " l_el_y=" << theta_home[3] << "\n";

    // Snap to theta_home with weight ramp — hold firmware position
    RunPhase1(pub, msg, theta_home, theta_home);

    std::cout << "[READY]" << std::endl;

    // Daemon command loop
    std::string line;
    while (!g_stop_requested && std::getline(std::cin, line)) {
        if (line.rfind("play ", 0) == 0) {
            std::string gesture_path = line.substr(5);

            std::vector<GestureFrame> frames;
            try {
                frames = LoadGesture(gesture_path);
            } catch (const std::exception& e) {
                std::cout << "[ERROR] Load failed: " << e.what() << std::endl;
                continue;
            }
            if (frames.empty()) {
                std::cout << "[ERROR] No frames loaded" << std::endl;
                continue;
            }

            // Snap current arm position before Phase 1
            while (!g_angles_valid && !g_stop_requested)
                std::this_thread::sleep_for(kSleep);
            if (g_stop_requested) break;
            std::array<float, 8> start_angles = g_current_angles;

            std::cout << "[INFO] Phase 1: cubic spline to start pose (1.5s)...\n";
            if (!RunPhase1(pub, msg, start_angles, frames[0].angles)) {
                // Stop requested during Phase 1 — safety ramp from current pos
                RunPhase3(pub, msg, g_current_angles, g_current_angles, 0.5f, false, false);
                std::cout << "[DONE]" << std::endl;
                continue;
            }

            // Phase 2
            std::array<float, 8> current_angles = frames[0].angles;
            RunPhase2(pub, msg, frames, current_angles);

            // Phase 3 — differentiated fault handling
            if (g_overheat_detected) {
                // Overheat: release torque immediately (kp=0) to stop heat generation
                std::cout << "[SAFETY] Overheat — releasing torque.\n";
                const int kRelease = static_cast<int>(0.3f / kControlDt);
                for (int i = 0; i < kRelease; ++i) {
                    float weight = 1.f - static_cast<float>(i) / kRelease;
                    PublishCmd(pub, msg, current_angles, kZeroDq, 0.f, 0.f, weight);
                    std::this_thread::sleep_for(kSleep);
                }
            } else if (g_fall_detected || g_stop_requested) {
                // Fall/stop: hold current position, ramp weight→0 over 0.5s
                RunPhase3(pub, msg, current_angles, current_angles, 0.5f, false, false);
            } else {
                // Normal: cubic spline to θ_home, hold weight=1.0, release after
                RunPhase3(pub, msg, current_angles, theta_home, 1.5f, true, true);
            }
            std::cout << "[DONE]" << std::endl;

        } else if (line == "home") {
            std::array<float, 8> cur = g_current_angles;
            std::cout << "[INFO] Home: cubic spline to theta_home (1.5s)...\n";
            RunPhase3(pub, msg, cur, theta_home, 1.5f, true, true);
            std::cout << "[HOME]" << std::endl;

        } else if (line == "stop") {
            std::cout << "[INFO] Stop command received.\n";
            break;
        }
    }

    // ScopeGuard destructor runs here
    std::cout << "[INFO] Daemon exiting.\n";
    return 0;
}
