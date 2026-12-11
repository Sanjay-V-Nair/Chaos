#pragma once

// Minimal Acclaim ASF/AMC reader for the codec bench (CMU mocap database, mocap.cs.cmu.edu). The root and each ASF
// bone become clip bones in ASF order; a bone starts at its parent's end. Following the CMU/AMCParser convention,
// a bone's local rotation is C · Rz·Ry·Rx(dofs) · C⁻¹ with C = Rz·Ry·Rx(axis). Lengths and root translation are
// multiplied by unit_to_m (CMU: 2.54 / 100 / 0.45 ≈ 0.0564). Confidence is 1 and contacts are 0.

#include "codec/clip.h"

#include <filesystem>
#include <string_view>

namespace chaos {

Result<Clip> parse_asf_amc(std::string_view asf, std::string_view amc, float unit_to_m, double rate_hz);
// <dir>/<subject>.asf is found from the AMC name "<subject>_<trial>.amc".
Result<Clip> load_amc(const std::filesystem::path& amc, float unit_to_m, double rate_hz);

}  // namespace chaos
