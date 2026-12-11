#pragma once

// Minimum-cost assignment (Hungarian algorithm, O(rows² · cols)). cost is row-major rows × cols with rows ≤ cols.
// Returns the column assigned to each row. Deterministic: ties go to the lowest column.

#include <cstddef>
#include <span>
#include <vector>

namespace chaos {

std::vector<int> hungarian(std::span<const float> cost, std::size_t rows, std::size_t cols);

}  // namespace chaos
