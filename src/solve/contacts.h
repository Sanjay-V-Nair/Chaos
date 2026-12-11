#pragma once

// Foot contact detection (spec §8.3 step 6).

#include "solve/contact_types.h"
#include "solve/rotations.h"

#include <span>

namespace chaos {

inline constexpr float kContactEnterHeight = 0.04f, kContactEnterSpeed = 0.30f;
inline constexpr float kContactExitHeight = 0.07f, kContactExitSpeed = 0.50f;
inline constexpr int kMinContactRun = 3;

// A foot is "low and slow" when min(ankle height − 0.039H, toe height) < enter height and the horizontal speed of
// the lower of the two < enter speed; it stays planted until exit height or exit speed (hysteresis). Runs shorter
// than 3 frames are removed (planted runs first, then free runs). Overrides apply last, in order.
// Runs per shot (anim.cuts): heights are measured from the shot's floor, the 5th percentile of the lower foot's
// height; a shot whose median hip height is below its median ankle height (upside down) gets no contacts.
Contacts detect_contacts(const BodyAnim& anim, float height_m, std::span<const ContactOverride> overrides);

}  // namespace chaos
