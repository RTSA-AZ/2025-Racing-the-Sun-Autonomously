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
 * @param value - The value being clamped.
 * @param minVal - The minimum range.
 * @param maxVal - The maximum range.
 * @returns A value "clamped" or within the range, if the value is outside. Or, the value itself if it is in the range.
 */
template<typename T>
float clamp(T value, float minVal, float maxVal)
{
    float v  = static_cast<float>(value);

    if (minVal > maxVal) {
        float temp = minVal;
        minVal = maxVal;
        maxVal = temp;
    }

    if (v < minVal) return minVal;
    if (v > maxVal) return maxVal;
    return v;
}

/** 
 * @brief Maps a value from one range to another with maximum precision between the five values.
 * @tparam T The type of the input value.
 * @param value The value to be mapped.
 * @param inMin The minimum of the input range.
 * @param inMax The maximum of the input range.
 * @param outMin The minimum of the output range.
 * @param outMax The maximum of the output range.
 * @returns The mapped value.
 */
template <typename T>
float mapTo(T value, float inMin, float inMax, float outMin, float outMax)
{
    float v = static_cast<float>(value);

    return (v - inMin) * (outMax - outMin) / (inMax - inMin) + outMin;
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
template <typename T>
float mapToClamped(T value, float inMin, float inMax, float outMin, float outMax)
{
    return clamp(mapTo(value, inMin, inMax, outMin, outMax), outMin, outMax);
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

template<typename T>
auto averageClosest(T a, T b, T c) -> T {
    if (
        abs(a - b) <= abs(a - c) && 
        abs(a - b) <= abs(b - c)
    ) return (a + b + 1) / 2;
    if (abs(a - c) <= abs(b - c)) return (a + c + 1) / 2;
    
    return (b + c + 1) / 2;
}

template<typename T>
void pushFixedArray(T value, T array[], size_t size) {
    for (size_t i = 0; i < size - 1; ++i) {
        array[i] = array[i + 1];
    }
    array[size - 1] = value;
}
#endif
