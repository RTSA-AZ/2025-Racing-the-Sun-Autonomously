# Structures

This README will cover structures, concepts and design decisions used in Arduino applications across the RTSA-2 codebase. 

## Generics/Templates

In Arduino C++, **templates** let you write a function or structure once and use it with different types. The compiler fills in the template parameters at compile time. Each type must support the operations used in the template.

### Function Template Example

The shared Arduino utilities use `swapVal` to exchange two values. In `template <typename T>`, `T` stands for a type. Both parameters are `T&`, so they refer to the original variables and must have the same type.

```c++
template <typename T>
void swapVal(T& a, T& b) {
    T temp = a;
    a = b;
    b = temp;
}

void setup() {
    Serial.begin(9600);

    int low = 10;
    int high = 20;
    swapVal(low, high); // The compiler deduces T as int.
    Serial.println(low);  // 20
    Serial.println(high); // 10

    float left = 1.5f;
    float right = 2.5f;
    swapVal(left, right); // The compiler deduces T as float.
    Serial.println(left, 1);  // 2.5
    Serial.println(right, 1); // 1.5
}

void loop() {}
```

You can paste this example into a new Arduino sketch and open the Serial Monitor at 9600 baud. You could also write `swapVal<int>(low, high)` to specify the type explicitly. A call such as `swapVal(low, left)` fails to compile because the arguments give conflicting types for `T`.

### Application to I2C

In SteerController, `readI2CBus` uses `template <size_t N, typename Bus>`. The caller supplies the byte count `N` at compile time, and the compiler deduces `Bus` from the bus object passed by reference. The function can use either a hardware `TwoWire` object such as `Wire` or a `SoftwareWire` object because both provide the methods the function calls, including `requestFrom()` and `read()`. The same byte count also sets the size of the returned `I2CPacket<N>`.

When several source files use a template, put its full definition in a header so the compiler can see it wherever it needs to generate code for a particular type or value. For example, `swapVal` is defined in `Arduino/shared_libs/include/ControllerUtils.h`.

## Blocking vs. Non-blocking Signals

There exists two different synchronous types of signal reads, *blocking* and *non-blocking*. 

### Blocking Signal Reading
*Blocking* signal reading is an easily setup signal reading method, however acts as a synchronous/polling method. This means that all other parts of the software that would execute sequentially following a *blocking* signal read would not execute until the signal is read. Methods such as `pulseIn()` in Arduino represent a *blocking* signal read, as the software will **continuously loop** on a `pulseIn(pin, timeout)` call until it completes or the timeout is reached. Similarly, it will only read the first value read in, meaning that an extended signal loses some of its data. For this reason, *blocking* signal reads are not preferred in complicated integrated systems as it pauses the entire control flow until the timeout is reached or the signal is read.

### Non-blocking Signal Reading
*Non-blocking* signal reading requires additional setup, but acts as an asynchronous/event-driven method. This ensures that sequential processes that follow a *non-blocking* signal continue to execute despite the read signal's state. This signal reading procedure also captures minute changes in signals, quickly adapting the read value in response.  In some cases, this would cause concurrency issues that may mutate the state of calculated values in methods/functions, returning incorrect calculations. By building in a system that stops signal writes at the point that a signal is read, assigns them to a separate value, then re-enables signal writes, this issue can be avoided. 

In Arduino, we use `interrupts` to create these *non-blocking* signal reads. By creating two external values that are assigned as `volatile` (changing during function state), the `width` and `start` of a pulse can be measured such as in the following ISR[^1]:
```c++
volatile unsigned int pulseStart = 0;
volatile unsigned int pulseWidth = 0;
int PIN_NUM = 2;
void pulseISR() {
    unsigned long now = micros();
    if (digitalRead(PIN_NUM) == HIGH) {
        pulseStart = now;
    } else {
        pulseWidth = now - pulseStart;
    }
}
```

Using this callback, we assign an interrupt to the pin within `setup()`:
```c++
volatile unsigned int pulseStart = 0;
volatile unsigned int pulseWidth = 0;
int PIN_NUM = 2;

void setup() {
    pinMode(PIN_NUM, INPUT);
     // Assigns an interrupt to apply the pulseISR() callback whenever pin 2 changes.
    attachInterrupt(digitalPinToInterrupt(PIN_NUM), pulseISR, CHANGE);
}

void pulseISR();...
```

And to read the value, we assign it safely within a function/loop to a separate "temporary" variable using `noInterrupts()` and `interrupts()` to quickly disable writing to the value, read the value, and then re-enable writing to it.:
```c++
volatile unsigned int pulseStart = 0;
volatile unsigned int pulseWidth = 0;
int PIN_NUM = 2;

void setup(); ...
void pulseISR();...

unsigned long readPulse() {
    unsigned long safePulseWidth = 0;

    noInterrupts(); //disable writing for a split second
    safePulseWidth = pulseWidth; //read the value into the temporary value
    interrupts(); //re-enable writing to the volatile value

    return safePulseWidth;
}
```

### Application

While *blocking* signal reads can be ideal for smaller projects reading from 1-2 signals, *non-blocking* reads allow for **consistent, asynchronous behavior** and prevents the system from stalling due to attempting to read inputs. It therefore allows the integrated system to continue operation despite reading from multiple inputs at once, reacting much faster to external stimuli.

Some examples of thisc an be seen in `RemoteHandler`, where *non-blocking* `interrupts` are used to quickly read from RC inputs while continuously sending steering information to the front steering controller and driving information to the back motor controller.

[^1]: Interrupt Service Routine, a callback function used to represent the "assignment" of a volatile pulse relative to when a condition is met (e.g. the falling edge is recorded).
