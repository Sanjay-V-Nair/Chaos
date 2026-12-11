#pragma once

// Floor, root pinning and foot IK lock (spec §8.3 step 7).

#include "solve/contact_types.h"
#include "solve/rotations.h"

namespace chaos {

inline constexpr int kLockBlendFrames = 3;

// Every step works per shot (anim.cuts): nothing is carried, blended or pinned across a cut.
// 1. Floor: shift root y so the median planted-foot sole height of the shot is 0.
// 2. Root pinning: on each frame where a foot stays planted, the root's x/z moves by the negative of that ankle's
//    horizontal step (averaged over planted feet). The correction accumulates, so the body stops sliding and
//    never snaps back.
// 3. Foot lock: two_bone_ik puts each planted ankle on its run-start x/z, never below the run's lowest ankle
//    height (rising follows the track), pole = the tracked knee pushed forward; weight 1 inside the run and
//    ramping to 0 over kLockBlendFrames frames outside it. Foot keeps its world rotation. Frames farther than kLockBlendFrames from a run keep their leg locals.
BodyAnim lock_feet(const BodyAnim& anim, const Contacts& contacts, float height_m);

// Max horizontal ankle drift from the run-start position inside any planted run, metres.
float foot_skate_m(const BodyAnim& anim, const Contacts& contacts);

}  // namespace chaos
