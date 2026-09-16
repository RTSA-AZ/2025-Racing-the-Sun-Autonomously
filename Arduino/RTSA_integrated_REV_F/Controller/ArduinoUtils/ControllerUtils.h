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

/** 
 * @brief Clamps a value to be within a range. Uses maximum precision between the three values.
 * @tparam T The type of the value being clamped.
 * @tparam U The type of the minimum range.
 * @tparam V The type of the maximum range.
 * @param value - The value being clamped.
 * @param minVal - The minimum range.
 * @param maxVal - The maximum range.
 * @returns A value "clamped" or within the range, if the value is outside. Or, the value itself if it is in the range.
 */
template <typename T, typename U, typename V>
auto clamp(T value, U minVal, V maxVal) -> decltype(value + minVal + maxVal)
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

/** 
 * @brief Maps a value from one range to another with maximum precision between the five values.
 * @tparam T The type of the input value.
 * @tparam U The type of the input range minimum.
 * @tparam V The type of the input range maximum.
 * @param value The value to be mapped.
 * @param inMin The minimum of the input range.
 * @param inMax The maximum of the input range.
 * @param outMin The minimum of the output range.
 * @param outMax The maximum of the output range.
 * @returns The mapped value.
 */
template <typename T, typename U, typename V, typename W, typename X>
auto mapTo(T value, U inMin, V inMax, W outMin, X outMax) -> decltype(value + inMin + inMax + outMin + outMax)
{
    using CommonType = decltype(value + inMin + inMax + outMin + outMax);

    CommonType v = static_cast<CommonType>(value);
    CommonType iMin = static_cast<CommonType>(inMin);
    CommonType iMax = static_cast<CommonType>(inMax);
    CommonType oMin = static_cast<CommonType>(outMin);
    CommonType oMax = static_cast<CommonType>(outMax);

    return (v - iMin) * (oMax - oMin) / (iMax - iMin) + oMin;
}

/**
 * @brief Maps a value from one range to another, then clamps it to be within the output range. Uses maximum precision between the five values.
 * @param value The value to be mapped.
 * @param inMin The minimum of the input range.
 * @param inMax The maximum of the input range.
 * @param outMin The minimum of the output range.
 * @param outMax The maximum of the output range.
 * @returns The mapped and clamped value.
 */
template <typename T, typename U, typename V, typename W, typename X>
auto mapToClamped(T value, U minNorm, V maxNorm, W minRange, X maxRange) -> decltype(value + minRange + maxRange + minNorm + maxNorm)
{
    return clamp(mapTo(value, minNorm, maxNorm, minRange, maxRange), minRange, maxRange);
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