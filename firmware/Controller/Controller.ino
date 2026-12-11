// Arduino firmware for dual-axis stepper motor control.
// Receives target steps through the serial port and generates
// synchronized pulse signals using Timer1.
//
// V2: homing with two KTP-15-L linear potentiometers (15 mm stroke,
// spring return). Each sensor sits at one end of one axis; the zero of
// that axis is the point where the robot starts to press the plunger.
//
// Wiring (both sensors):
//   red   -> 5V
//   black -> GND
//   green -> A0 (sensor on the axis driven by pins 2/3)
//         -> A1 (sensor on the axis driven by pins 12/13)
// Swapping red/black only inverts the reading; the firmware measures the
// change from the rest value, so either orientation works.

#include <Arduino.h>
#include <avr/interrupt.h>

// =====================================================
// Timer configuration
// =====================================================

// STEP pulse half-period (toggle interval)
#define STEP_TOGGLE_US 25UL

// Timer1 prescaler
#define TIMER1_PRESCALER 8UL

// Automatically calculate Timer1 compare value
//
// OCR1A = F_CPU × time / prescaler / 1,000,000 - 1
//
constexpr uint32_t TIMER1_COUNTS =
    (F_CPU / TIMER1_PRESCALER) * STEP_TOGGLE_US / 1000000UL;

constexpr uint16_t TIMER1_COMPARE =
    static_cast<uint16_t>(TIMER1_COUNTS - 1UL);

// =====================================================
// Pin assignment
// =====================================================

constexpr uint8_t Pulse_X = 2;
constexpr uint8_t DIR_X   = 3;

constexpr uint8_t Pulse_Y = 12;
constexpr uint8_t DIR_Y   = 13;

// Distance sensors (wiper / green wire)
constexpr uint8_t SENSOR_X = A0;   // axis driven by Pulse_X / DIR_X
constexpr uint8_t SENSOR_Y = A1;   // axis driven by Pulse_Y / DIR_Y

// =====================================================
// Homing configuration
// =====================================================
//
// KTP-15-L: 15 mm over the full ADC range -> about 68 counts per mm
// (if the resistive track covers the whole stroke).

constexpr long STEPS_PER_MM = 6400;

// Plunger compression (ADC counts from rest) that defines "touching".
constexpr int TRIGGER_COUNTS = 8;       // ~0.12 mm (readings are stable to +-1)
// Compression below which the sensor is considered released.
constexpr int RELEASE_COUNTS = 4;       // ~0.06 mm, must stay below TRIGGER
// Protection during normal moves after homing: stop if pressed this much.
constexpr int HARD_LIMIT_COUNTS = 500;  // ~7 mm of the 15 mm stroke
// Consecutive readings above the threshold needed to accept a trigger.
constexpr uint8_t CONFIRM_READS = 3;

// Maximum travel while searching for a sensor.
constexpr long MAX_HOME_TRAVEL_STEPS = 400L * STEPS_PER_MM;   // 400 mm
// Distance moved away from the sensor before taking the rest value and
// between the fast and slow approaches.
constexpr long BACKOFF_STEPS = 2L * STEPS_PER_MM;             // 2 mm
// Extra room for the slow approach after backing off.
constexpr long SLOW_SEARCH_STEPS = 5L * STEPS_PER_MM;         // 5 mm
// If the plunger has not returned after the first back-off, keep moving
// away in small chunks (waiting for the spring) up to this extra distance.
constexpr long RELEASE_CHUNK_STEPS = STEPS_PER_MM / 2;        // 0.5 mm
constexpr long MAX_EXTRA_BACKOFF_STEPS = 10L * STEPS_PER_MM;  // 10 mm
constexpr unsigned long RELEASE_SETTLE_MS = 150;

// Step half-periods (us) and how often the sensor is read (in steps).
constexpr unsigned int FAST_HALF_US = 18;    // ~3.1 mm/s (same as normal moves)
constexpr unsigned int SLOW_HALF_US = 100;   // ~0.7 mm/s
constexpr uint16_t FAST_CHECK_EVERY = 64;    // ~0.01 mm
constexpr uint16_t SLOW_CHECK_EVERY = 4;

// =====================================================
// Software travel limits (active only on homed axes)
// =====================================================
//
// After homing, each axis may only move between its home point (0, the
// sensor) and this maximum distance away from it. A move that would leave
// that range is rejected before it starts ("ERROR: OUT_OF_RANGE").
// Index 0 = channel X (pins 2/3)   = axis y of movingdevice3_0 / MATLAB
// Index 1 = channel Y (pins 12/13) = axis x of movingdevice3_0 / MATLAB
constexpr long MAX_TRAVEL_STEPS[2] = {
    200L * STEPS_PER_MM,    // y: 200 mm
    240L * STEPS_PER_MM     // x: 240 mm
};

// =====================================================
// Motion state
// =====================================================

volatile long targetXStep = 0;
volatile long targetYStep = 0;

volatile long generatedXStep = 0;
volatile long generatedYStep = 0;

volatile bool donePending = false;
volatile bool stepLevel = false;

// Sensor rest value (plunger free) and homing state, per axis.
int sensorRest[2] = {0, 0};
bool axisHomed[2] = {false, false};
// Direction of the sensor (as in setDirection) and position of each homed
// axis, in steps measured away from the sensor (0 = home).
bool homeTowardsPositive[2] = {false, false};
long homePosition[2] = {0, 0};

// Prevent invalid timer configuration
static_assert(TIMER1_COUNTS >= 1,
              "STEP_TOGGLE_US is too small");

// =====================================================
// Axis helpers (index 0 = X / pins 2,3 ; index 1 = Y / pins 12,13)
// =====================================================

uint8_t pulsePin(uint8_t axis)  { return axis == 0 ? Pulse_X : Pulse_Y; }
uint8_t sensorPin(uint8_t axis) { return axis == 0 ? SENSOR_X : SENSOR_Y; }
char axisName(uint8_t axis)     { return axis == 0 ? 'X' : 'Y'; }

// Same direction convention as the "x,y" move command.
void setDirection(uint8_t axis, bool positive)
{
    if (axis == 0)
        digitalWrite(DIR_X, positive ? LOW : HIGH);
    else
        digitalWrite(DIR_Y, positive ? HIGH : LOW);
}

int averageSensor(uint8_t axis)
{
    long sum = 0;
    for (uint8_t k = 0; k < 16; k++)
        sum += analogRead(sensorPin(axis));
    return static_cast<int>(sum / 16);
}

int compression(uint8_t axis)
{
    return abs(analogRead(sensorPin(axis)) - sensorRest[axis]);
}

// =====================================================
// Timer1 initialization
// =====================================================

void setupTimer1()
{
    noInterrupts();

    TCCR1A = 0;
    TCCR1B = 0;
    TCNT1  = 0;

    OCR1A = TIMER1_COMPARE;

    // CTC mode
    TCCR1B |= (1 << WGM12);

    // Prescaler = 8
    TCCR1B |= (1 << CS11);

    // Timer interrupt disabled until a motion starts
    TIMSK1 &= ~(1 << OCIE1A);

    interrupts();
}

// =====================================================
// Timer1 interrupt
//
// Generates STEP pulses for both axes simultaneously.
// One complete pulse consists of one HIGH and one LOW phase.
// =====================================================

ISR(TIMER1_COMPA_vect)
{
    stepLevel = !stepLevel;

    if (stepLevel)
    {
        // Rising edge
        if (generatedXStep < targetXStep)
        {
            digitalWrite(Pulse_X, HIGH);
            generatedXStep++;
        }

        if (generatedYStep < targetYStep)
        {
            digitalWrite(Pulse_Y, HIGH);
            generatedYStep++;
        }
    }
    else
    {
        // Falling edge
        digitalWrite(Pulse_X, LOW);
        digitalWrite(Pulse_Y, LOW);

        // Stop the timer when both axes finish
        if (generatedXStep >= targetXStep &&
            generatedYStep >= targetYStep)
        {
            TIMSK1 &= ~(1 << OCIE1A);
            donePending = true;
        }
    }
}

// =====================================================
// Arduino initialization
// =====================================================

void setup()
{
    pinMode(Pulse_X, OUTPUT);
    pinMode(Pulse_Y, OUTPUT);

    pinMode(DIR_X, OUTPUT);
    pinMode(DIR_Y, OUTPUT);

    Serial.begin(9600);
    Serial.setTimeout(100);

    setupTimer1();

    Serial.println("READY");
}

// =====================================================
// Timer-driven motion (normal "x,y" command)
// =====================================================

void startMovement()
{
    generatedXStep = 0;
    generatedYStep = 0;

    TCNT1 = 0;

    TIMSK1 &= ~(1 << OCIE1A);

    donePending = false;
    stepLevel = false;

    digitalWrite(Pulse_X, LOW);
    digitalWrite(Pulse_Y, LOW);

    // Skip timer if no movement is required
    if (targetXStep == 0 && targetYStep == 0)
    {
        donePending = true;
        return;
    }

    // Enable Timer1 compare interrupt
    TIMSK1 |= (1 << OCIE1A);
}

void stopMovement()
{
    TIMSK1 &= ~(1 << OCIE1A);
    digitalWrite(Pulse_X, LOW);
    digitalWrite(Pulse_Y, LOW);
    donePending = false;
}

// Waits for the timer motion to finish. Returns the axis index whose
// sensor exceeded the hard limit, or -1 if the motion completed.
int waitForMotion()
{
    while (!donePending)
    {
        for (uint8_t axis = 0; axis < 2; axis++)
        {
            if (axisHomed[axis] && compression(axis) > HARD_LIMIT_COUNTS)
            {
                stopMovement();
                return axis;
            }
        }
    }
    donePending = false;
    return -1;
}

// =====================================================
// Software-timed motion (homing)
// =====================================================

void stepOnce(uint8_t axis, unsigned int halfUs)
{
    digitalWrite(pulsePin(axis), HIGH);
    delayMicroseconds(halfUs);
    digitalWrite(pulsePin(axis), LOW);
    delayMicroseconds(halfUs);
}

void moveSteps(uint8_t axis, bool positive, long steps, unsigned int halfUs)
{
    setDirection(axis, positive);
    for (long k = 0; k < steps; k++)
        stepOnce(axis, halfUs);
}

// Moves until the plunger is pressed by TRIGGER_COUNTS (confirmed over
// CONFIRM_READS readings). Returns false if maxSteps is reached first.
bool seekSensor(uint8_t axis, bool positive, long maxSteps,
                unsigned int halfUs, uint16_t checkEvery)
{
    setDirection(axis, positive);
    uint8_t confirmed = 0;
    for (long k = 0; k < maxSteps; k++)
    {
        if (k % checkEvery == 0)
        {
            if (compression(axis) > TRIGGER_COUNTS)
            {
                if (++confirmed >= CONFIRM_READS)
                    return true;
            }
            else
            {
                confirmed = 0;
            }
        }
        stepOnce(axis, halfUs);
    }
    return false;
}

// Homing sequence for one axis. "positive" is the direction towards the
// sensor, with the same sign convention as the "x,y" move command.
void homeAxis(uint8_t axis, bool positive)
{
    axisHomed[axis] = false;

    // 1) Move away first, in case the robot is already pressing the
    //    sensor, then store the rest value of the free plunger.
    moveSteps(axis, !positive, BACKOFF_STEPS, FAST_HALF_US);
    delay(50);
    sensorRest[axis] = averageSensor(axis);

    // 2) Fast approach.
    if (!seekSensor(axis, positive, MAX_HOME_TRAVEL_STEPS,
                    FAST_HALF_US, FAST_CHECK_EVERY))
    {
        Serial.print("ERROR: HOME_NOT_FOUND ");
        Serial.println(axisName(axis));
        return;
    }

    int triggerValue = averageSensor(axis);

    // 3) Back off and check that the plunger returned. If it has not,
    //    keep moving away in small chunks, giving the spring time.
    moveSteps(axis, !positive, BACKOFF_STEPS, FAST_HALF_US);
    long backedOff = BACKOFF_STEPS;
    delay(RELEASE_SETTLE_MS);
    int value = averageSensor(axis);
    while (abs(value - sensorRest[axis]) > RELEASE_COUNTS &&
           backedOff < BACKOFF_STEPS + MAX_EXTRA_BACKOFF_STEPS)
    {
        moveSteps(axis, !positive, RELEASE_CHUNK_STEPS, FAST_HALF_US);
        backedOff += RELEASE_CHUNK_STEPS;
        delay(RELEASE_SETTLE_MS);
        value = averageSensor(axis);
    }
    if (abs(value - sensorRest[axis]) > RELEASE_COUNTS)
    {
        // Diagnostic values: rest, at trigger, after backing off.
        Serial.print("ERROR: HOME_NOT_RELEASED ");
        Serial.print(axisName(axis));
        Serial.print(" rest=");
        Serial.print(sensorRest[axis]);
        Serial.print(" trigger=");
        Serial.print(triggerValue);
        Serial.print(" now=");
        Serial.println(value);
        return;
    }

    // 4) Slow approach: this position is the zero of the axis.
    if (!seekSensor(axis, positive, backedOff + SLOW_SEARCH_STEPS,
                    SLOW_HALF_US, SLOW_CHECK_EVERY))
    {
        Serial.print("ERROR: HOME_NOT_FOUND ");
        Serial.println(axisName(axis));
        return;
    }

    axisHomed[axis] = true;
    homeTowardsPositive[axis] = positive;
    homePosition[axis] = 0;
    Serial.println("DONE");
}

// Position (steps away from the sensor) that a homed axis would reach with
// a signed move of "steps" in the "x,y" convention.
long positionAfter(uint8_t axis, long steps)
{
    return homePosition[axis] + (homeTowardsPositive[axis] ? -steps : steps);
}

bool insideLimits(uint8_t axis, long steps)
{
    if (!axisHomed[axis])
        return true;    // no limits until the axis has been homed
    long target = positionAfter(axis, steps);
    return target >= 0 && target <= MAX_TRAVEL_STEPS[axis];
}

// =====================================================
// Main loop
//
// Serial protocol:
//
//   Host -> Arduino
//       ID?                  identity query
//       S?                   raw sensor readings
//       xStep,yStep          relative move (timer driven)
//       HX+ / HX- / HY+ / HY-  home one axis towards + or -
//
//   Arduino -> Host
//       MOVINGDEVICE_V2
//       SENS,<A0>,<A1>
//       RECEIVED
//       DONE
//       ERROR: OUT_OF_RANGE X|Y|XY  move rejected (outside 0..MAX_TRAVEL)
//       ERROR: LIMIT X|Y            sensor pressed during a move
//       ERROR: HOME_NOT_FOUND X|Y   sensor not reached
//       ERROR: HOME_NOT_RELEASED X|Y
//       ERROR: INVALID FORMAT
// =====================================================

void loop()
{
    if (Serial.available())
    {
        String command = Serial.readStringUntil('\n');
        command.trim();

        // Harmless identity query.
        if (command == "ID?")
        {
            Serial.println("MOVINGDEVICE_V2");
            return;
        }

        // Raw sensor values, for wiring checks and threshold tuning.
        if (command == "S?")
        {
            Serial.print("SENS,");
            Serial.print(analogRead(SENSOR_X));
            Serial.print(",");
            Serial.println(analogRead(SENSOR_Y));
            return;
        }

        // Homing: HX+, HX-, HY+, HY-
        if (command.length() == 3 && command.charAt(0) == 'H' &&
            (command.charAt(1) == 'X' || command.charAt(1) == 'Y') &&
            (command.charAt(2) == '+' || command.charAt(2) == '-'))
        {
            uint8_t axis = command.charAt(1) == 'X' ? 0 : 1;
            bool positive = command.charAt(2) == '+';
            Serial.println("RECEIVED");
            homeAxis(axis, positive);
            return;
        }

        int comma = command.indexOf(',');

        if (comma >= 0)
        {
            long xStep = command.substring(0, comma).toInt();
            long yStep = command.substring(comma + 1).toInt();

            // Software limits: reject the whole move before it starts.
            bool okX = insideLimits(0, xStep);
            bool okY = insideLimits(1, yStep);
            if (!okX || !okY)
            {
                Serial.print("ERROR: OUT_OF_RANGE ");
                if (!okX) Serial.print('X');
                if (!okY) Serial.print('Y');
                Serial.println();
                return;
            }

            // Configure motor directions
            setDirection(0, xStep >= 0);
            setDirection(1, yStep >= 0);

            // Store absolute step counts
            targetXStep = labs(xStep);
            targetYStep = labs(yStep);

            Serial.println("RECEIVED");

            startMovement();

            // Wait until motion finishes (or a homed sensor is pressed)
            int limitAxis = waitForMotion();
            if (limitAxis >= 0)
            {
                // The position is no longer known: homing is required again.
                axisHomed[0] = false;
                axisHomed[1] = false;
                Serial.print("ERROR: LIMIT ");
                Serial.println(axisName(limitAxis));
                return;
            }

            if (axisHomed[0]) homePosition[0] = positionAfter(0, xStep);
            if (axisHomed[1]) homePosition[1] = positionAfter(1, yStep);
            Serial.println("DONE");
        }
        else
        {
            Serial.println("ERROR: INVALID FORMAT");
        }
    }
}
