#ifndef ARDUINO_UTILS_H
#define ARDUINO_UTILS_H

template<typename T>
void swapVal(T& a, T& b) {
    T temp = a;
    a = b;
    b = temp;
}

template <typename T>
T clamp(T value, T min, T max) {
    if (min > max) swapVal(min, max);
    
    if (value < min) return min;
    if (value > max) return max;
    return value;
}
#endif