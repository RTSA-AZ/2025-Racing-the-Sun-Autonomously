#ifndef ARDUINO_UTILS_H
#define ARDUINO_UTILS_H
#include "Arduino.h"

/** Swaps the VALUES (not pointers) of two variables of the same type.
* @param {any} a - The first value.
* @param {any} b - The second value.
*/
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

//TODO: Clamping first seems backwards, maybe these functions need refinement.
//TODO: maybe add signed as a flag instead of adding another function for it
template <typename T, typename U>
auto signed1000ToMicroSeconds(T value, U minMapped, U maxMapped) -> decltype(map(value, -1000, 1000, minMapped, maxMapped)) {
    auto newVal = clamp(value, -1000.0f, 1000.0f);
    return clamp(map(newVal, -1000, 1000, minMapped, maxMapped), minMapped, maxMapped); //clamp again in case mapped value fell outside range
}

template <typename T, typename U>
auto unsigned1000ToMicroSeconds(T value, U minMapped, U maxMapped) -> decltype(map(value, 0, 1000, minMapped, maxMapped)) {
    auto newVal = clamp(value, 0.0f, 1000.0f);
    return clamp(map(newVal, 0, 1000, minMapped, maxMapped), minMapped, maxMapped); //clamp again in case mapped value fell outside range
}

/** Filers values that have not reached a certain threshold in different from the previous value.
* @param {number} newVal - The value being tested for being within change threshold.
* @param {number} oldVal - The value being tested AGAINST; the previous value held.
* @param {number} thresHold - The threshold that the new value will be accepted at.
* @returns {number} The old value if newVal does not meet the threshold, or the new value if it does.
*/
template <typename T, typename U> 
auto holdFilter(T newVal, T oldVal, U threshold) -> T {
    if (abs(newVal - oldVal) <= threshold) return oldVal;
    return newVal;
}

#endif

//TODO: map() with float precision (instead of using default Arduino Library map, which converts to int type before calculation)