#include "pose2d/pose_types.h"

namespace chaos {

const std::array<std::string_view, kHalpeCount> kHalpeNames{
    "nose",          "left_eye",       "right_eye",      "left_ear",        "right_ear",       "left_shoulder",
    "right_shoulder", "left_elbow",    "right_elbow",    "left_wrist",      "right_wrist",     "left_hip",
    "right_hip",     "left_knee",      "right_knee",     "left_ankle",      "right_ankle",     "head",
    "neck",          "hip",            "left_big_toe",   "right_big_toe",   "left_small_toe",  "right_small_toe",
    "left_heel",     "right_heel"};

const std::array<std::int16_t, kHalpeCount> kHalpeParents{
    18,  // 0 nose ← neck
    0,   // 1 left_eye ← nose
    0,   // 2 right_eye ← nose
    1,   // 3 left_ear ← left_eye
    2,   // 4 right_ear ← right_eye
    18,  // 5 left_shoulder ← neck
    18,  // 6 right_shoulder ← neck
    5,   // 7 left_elbow
    6,   // 8 right_elbow
    7,   // 9 left_wrist
    8,   // 10 right_wrist
    19,  // 11 left_hip ← hip
    19,  // 12 right_hip ← hip
    11,  // 13 left_knee
    12,  // 14 right_knee
    13,  // 15 left_ankle
    14,  // 16 right_ankle
    18,  // 17 head ← neck
    19,  // 18 neck ← hip
    -1,  // 19 hip (root)
    15,  // 20 left_big_toe ← left_ankle
    16,  // 21 right_big_toe
    15,  // 22 left_small_toe
    16,  // 23 right_small_toe
    15,  // 24 left_heel
    16,  // 25 right_heel
};

}  // namespace chaos
