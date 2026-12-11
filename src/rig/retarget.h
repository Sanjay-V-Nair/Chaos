#pragma once

// Canonical motion → the user's rig (spec §9). Each mapped rig bone takes the canonical bone's world rotation,
// corrected once so that the rig bone's bind direction lines up with the canonical T-pose direction; unmapped rig
// bones keep their bind rotation. Root motion is the canonical Hips path scaled by rig hips height over canonical
// hips height, carried by the rig's first bone.

#include "codec/clip.h"
#include "rig/bone_map.h"

namespace chaos {

// canonical: a clip on the 22-bone canonical skeleton. The result is on the rig skeleton (rig names, parents, bind
// offsets) with the same frames, timing, contacts and meta; confidence is the mapped canonical bone's (1 unmapped).
Result<Clip> retarget(const Clip& canonical, const Rig& rig, const BoneMap& map);

}  // namespace chaos
