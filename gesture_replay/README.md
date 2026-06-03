# gesture_replay

C++ binary phát lại gesture JSON qua DDS `rt/joint_ctrl` cho 8 khớp tay Booster K1.

## Build (trên robot)

```bash
ssh booster@misa-k1.local
cd /home/booster/gesture_replay
mkdir -p build && cd build
cmake .. -DCMAKE_BUILD_TYPE=Release
make -j$(nproc)
```

Sau khi build, binary sẽ ở `build/gesture_replay`.

## Run

```bash
cd /home/booster/gesture_replay/build
export LD_LIBRARY_PATH=/home/booster/booster_robotics_sdk/lib/aarch64:/home/booster/booster_robotics_sdk/third_party/lib/aarch64
./gesture_replay 127.0.0.1 /home/booster/gesture_json/gesture_xxx.json
```

## Protocol

1. Kiểm tra robot không ở `kDamping`
2. Switch `kWalking` nếu cần
3. `UpperBodyCustomControl(true)` API 2030
4. Ramp weight 0→1 trong 3s về vị trí bắt đầu
5. Playback 50Hz với nội suy + feedforward velocity
6. Ramp weight 1→0 trong 2s
7. `UpperBodyCustomControl(false)` trả quyền cho daemon
