#include <array>
#include <chrono>
#include <cmath>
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

struct JointLimits { float min, max; };
static const std::array<JointLimits, 8> kArmLimits = {{
    {-3.14f,  3.14f},  // l_shoulder_pitch
    {-1.57f,  1.57f},  // l_shoulder_roll
    {-2.79f,  2.79f},  // l_elbow_pitch
    {-1.57f,  1.57f},  // l_elbow_yaw
    {-3.14f,  3.14f},  // r_shoulder_pitch
    {-1.57f,  1.57f},  // r_shoulder_roll
    {-2.79f,  2.79f},  // r_elbow_pitch
    {-1.57f,  1.57f},  // r_elbow_yaw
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

// Compute velocity from two adjacent frames (rad/s)
std::array<float, 8> CalcVelocity(const GestureFrame& a, const GestureFrame& b) {
    std::array<float, 8> dq;
    float dt = static_cast<float>(b.t - a.t);
    if (dt <= 0.f) { dq.fill(0.f); return dq; }
    for (int i = 0; i < 8; ++i) {
        dq[i] = std::clamp((b.angles[i] - a.angles[i]) / dt,
                           -3.0f, 3.0f);  // cap at 3 rad/s (safe)
    }
    return dq;
}

// FIX 1: Linear interpolate between two frames
std::array<float, 8> Interpolate(const GestureFrame& a, const GestureFrame& b, double t) {
    if (b.t <= a.t) return a.angles;
    float alpha = std::clamp(static_cast<float>((t - a.t) / (b.t - a.t)), 0.f, 1.f);
    std::array<float, 8> result;
    for (int i = 0; i < 8; ++i) {
        result[i] = a.angles[i] + (b.angles[i] - a.angles[i]) * alpha;
    }
    return result;
}

void PublishCmd(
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
        msg.motor_cmd().at(idx).kp(kp);
        msg.motor_cmd().at(idx).kd(kd);
        msg.motor_cmd().at(idx).weight(weight);
    }
    pub->Write(&msg);
}

int main(int argc, char const* argv[]) {
    if (argc < 3) {
        std::cout << "Usage: " << argv[0] << " <networkInterface> <gesture.json>\n";
        return -1;
    }

    std::vector<GestureFrame> frames = LoadGesture(argv[2]);
    if (frames.empty()) {
        std::cerr << "[ERROR] No frames loaded\n";
        return -1;
    }

    booster::robot::ChannelFactory::Instance()->Init(0, argv[1]);

    booster::robot::b1::B1LocoClient loco_client;
    loco_client.Init();
    std::this_thread::sleep_for(std::chrono::milliseconds(500));

    // FIX 3: Check current mode, only switch if needed
    booster::robot::b1::GetModeResponse mode_resp;
    loco_client.GetMode(mode_resp);
    std::cout << "[INFO] Current mode: " << static_cast<int>(mode_resp.mode_) << "\n";

    if (mode_resp.mode_ == booster::robot::RobotMode::kDamping) {
        std::cerr << "[ERROR] Robot is in kDamping — cannot proceed safely.\n";
        return -1;
    }

    if (mode_resp.mode_ != booster::robot::RobotMode::kWalking) {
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
    std::this_thread::sleep_for(std::chrono::milliseconds(500));

    booster::robot::ChannelPublisherPtr<booster_interface::msg::LowCmd> pub;
    pub.reset(new booster::robot::ChannelPublisher<booster_interface::msg::LowCmd>(
        std::string(kTopicJointCtrl)));
    pub->InitChannel();

    booster_interface::msg::LowCmd msg;
    for (size_t i = 0; i < kJointCntK1; ++i) {
        msg.motor_cmd().push_back(booster_interface::msg::MotorCmd{});
    }

    // FIX 2: Tăng kp để giảm tracking lag
    const float kKp = 50.f;
    const float kKd = 4.f;
    const float kControlDt = 0.02f;
    const auto kSleep = std::chrono::milliseconds(20);

    // Phase 1: smooth init → first frame (3s), dq=0 (slow controlled move)
    std::cout << "[INFO] Phase 1: moving to start position (3s)...\n";
    const int kInitSteps = static_cast<int>(3.0f / kControlDt);
    const std::array<float, 8> kZero = {};
    const std::array<float, 8> kZeroDq = {};
    for (int i = 0; i < kInitSteps; ++i) {
        float progress = static_cast<float>(i) / kInitSteps;
        std::array<float, 8> interp;
        for (int j = 0; j < 8; ++j) {
            interp[j] = kZero[j] + (frames[0].angles[j] - kZero[j]) * progress;
        }
        float weight = std::min(progress * 2.f, 1.f);
        PublishCmd(pub, msg, interp, kZeroDq, kKp, kKd, weight);
        std::this_thread::sleep_for(kSleep);
    }

    std::cout << "[INFO] At start position. Press ENTER to start playback...\n";
    std::cin.get();

    // Phase 2: playback with interpolation + feedforward velocity
    std::cout << "[INFO] Phase 2: playing gesture...\n";
    const auto playback_start = std::chrono::steady_clock::now();
    size_t fi = 0;

    while (true) {
        double elapsed = std::chrono::duration<double>(
            std::chrono::steady_clock::now() - playback_start).count();

        if (elapsed >= frames.back().t) break;

        // Advance index to bracket current time
        while (fi + 1 < frames.size() - 1 && frames[fi + 1].t <= elapsed) {
            ++fi;
        }

        // Interpolate position + feedforward velocity from adjacent frames
        std::array<float, 8> angles;
        std::array<float, 8> dq_ff;
        if (fi + 1 < frames.size()) {
            angles = Interpolate(frames[fi], frames[fi + 1], elapsed);
            dq_ff  = CalcVelocity(frames[fi], frames[fi + 1]);
        } else {
            angles = frames.back().angles;
            dq_ff.fill(0.f);
        }

        PublishCmd(pub, msg, angles, dq_ff, kKp, kKd, 1.f);
        std::this_thread::sleep_for(kSleep);
    }
    std::cout << "[INFO] Playback done.\n";

    // Phase 3: smooth exit (2s, weight 1→0), dq=0
    std::cout << "[INFO] Phase 3: releasing arm control (2s)...\n";
    const int kExitSteps = static_cast<int>(2.0f / kControlDt);
    const std::array<float, 8> kZeroDqExit = {};
    for (int i = 0; i < kExitSteps; ++i) {
        float weight = 1.f - static_cast<float>(i) / kExitSteps;
        PublishCmd(pub, msg, frames.back().angles, kZeroDqExit, kKp, kKd, weight);
        std::this_thread::sleep_for(kSleep);
    }

    loco_client.UpperBodyCustomControl(false);
    std::cout << "[INFO] Done. Firmware has arm control.\n";
    return 0;
}
