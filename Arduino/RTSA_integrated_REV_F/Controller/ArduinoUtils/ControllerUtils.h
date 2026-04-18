#ifndef ARDUINO_UTILS_H
#define ARDUINO_UTILS_H

#include <type_traits>

template<typename T>
void swapVal(T& a, T& b) {
    T temp = a;
    a = b;
    b = temp;
}

/** Clamps a value to be within a range. Uses maximum precision between the three values.
 * @param {number} value - The value being clamped.
 * @param {number} minVal - The minimum range.
 * @param {number} maxVal - The maximum range.
 * @returns A value "clamped" or within the range, if the value is outside. Or, the value itself if it is in the range.
 */
template <typename T, typename U, typename V>
auto clamp(T value, U minVal, V maxVal) 
    -> decltype(value + minVal + maxVal)
{
    using CommonType = decltype(value + minVal + maxVal);

    CommonType v  = static_cast<CommonType>(value);
    CommonType lo = static_cast<CommonType>(minVal);
    CommonType hi = static_cast<CommonType>(maxVal);

    if (lo > hi) {
        CommonType temp = lo;
        lo = hi;
        hi = temp;
    }

    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

//TODO: map() with float precision (instead of using default Arduino Library map, which converts to int type before calculation)