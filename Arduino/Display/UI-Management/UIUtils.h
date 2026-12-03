#pragma once

constexpr int percentOf(int dimension, int percent) {
    return static_cast<long>(dimension) * percent / 100;
}
