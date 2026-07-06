# smart-medicine-dispenser
/*
===========================================================================
 Autonomous Emergency Response Robot - Final Production Firmware
 Architecture: Non-blocking, Asynchronous Failsafe State Machine
 Robustness: Staggered Sensor Interrogation & Consecutive Glitch Filter
===========================================================================
*/

#include <ESP32Servo.h>
#include <ctype.h> 

// ==========================================
// PIN CONFIGURATION
// ==========================================
// DC Motor Control Pins (L298N H-Bridge)
const uint8_t IN1 = 26; 
const uint8_t IN2 = 27;
const uint8_t IN3 = 14; 
const uint8_t IN4 = 12;
const uint8_t ENA = 25; 
const uint8_t ENB = 33;

// HC-SR04 Ultrasonic Distance Sensor Pins
const uint8_t TRIG_LEFT  = 17; 
const uint8_t ECHO_LEFT  = 16;
const uint8_t TRIG_FRONT = 4;  
const uint8_t ECHO_FRONT = 2;
const uint8_t TRIG_RIGHT = 19; 
const uint8_t ECHO_RIGHT = 18;

// Mechanical Cargo Subsystem Pins
const uint8_t SERVO_PIN  = 13;

// ==========================================
// CONSTANTS & TIMERS
// ==========================================
const int MOTOR_SPEED = 180; 
const int DOOR_OPEN = 90;
const int DOOR_CLOSED = 0;

// Non-blocking timings (milliseconds)
const unsigned long RECOVERY_TIME = 800;   
const unsigned long DOOR_HOLD_TIME = 3000; 
const unsigned long SENSOR_INTERVAL = 30;   // Shortened because we only read ONE sensor per execution frame
const unsigned long COMMAND_TIMEOUT = 3000; // Watchdog: Drops tracks if laptop link drops for 3s
const unsigned long TELEMETRY_INTERVAL = 1000;

const unsigned int CRITICAL_DIST = 20;

// ==========================================
// SYSTEM STATES & SYSTEM CLOCKS
// ==========================================
Servo doorServo;
bool isDoorOpen = false;

// Asynchronous Escape Turn State Control (Replaces Blocking Delays)
enum MotionState { NORMAL, EVADING };
MotionState currentMotionState = NORMAL;
unsigned long escapeManeuverStartTime = 0;

unsigned long doorOpenStartTime = 0;
unsigned long lastSensorReadTime = 0;
unsigned long lastCommandTime = 0;   
unsigned long lastStatusTime = 0;    

unsigned int distLeft = 100;
unsigned int distFront = 100;
unsigned int distRight = 100;

// Glitch Filtering & Staggering Variables
uint8_t sensorTurn = 0;             // Tracks which sensor's turn it is to read
uint8_t consecutiveThreats = 0;     // Counter to validate real hazards vs sensor noise

char targetDirection = 'S';         // Active commanded vector from Laptop AI

// ==========================================
// FUNCTION PROTOTYPES
// ==========================================
void forward(); void backward(); void left(); void right(); void stopRobot();
void openDoor(); void closeDoor();
void readNextSensor();
unsigned int getDistance(uint8_t trigPin, uint8_t echoPin);
void processNavigationLogic();
void checkFailsafes();
void sendTelemetryHeartbeat();
void executeCommand(char cmd);

// ==========================================
// SETUP
// ==========================================
void setup() {
    Serial.begin(115200);

    // Motor Driver Configuration
    pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
    pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);

    // Modern ESP32 Arduino Core 3.x PWM Configuration
    ledcAttach(ENA, 1000, 8);
    ledcAttach(ENB, 1000, 8);

    // Ultrasonic Sensor Configuration
    pinMode(TRIG_LEFT, OUTPUT);  pinMode(ECHO_LEFT, INPUT);
    pinMode(TRIG_FRONT, OUTPUT); pinMode(ECHO_FRONT, INPUT);
    pinMode(TRIG_RIGHT, OUTPUT); pinMode(ECHO_RIGHT, INPUT);

    // Cargo Assembly Attachment
    doorServo.attach(SERVO_PIN);
    doorServo.write(constrain(DOOR_CLOSED, 0, 180)); // Strict physical clamp ceiling

    stopRobot();
    lastCommandTime = millis(); // Benchmark initial watchdog link
    Serial.println("[INFO] Exhibition-Hardened Subsystem Online.");
}

// ==========================================
// CORE EXECUTIVE LOOP
// ==========================================
void loop() {
    // 1. Check laptop commands instantly
    while (Serial.available()) {
        char cmd = toupper(Serial.read());
        executeCommand(cmd);
    }

    // 2. Continuous Watchdog Failsafe Monitoring
    checkFailsafes();

    // 3. Staggered non-blocking background sensor parsing
    if (millis() - lastSensorReadTime >= SENSOR_INTERVAL) {
        lastSensorReadTime = millis();
        readNextSensor();
        processNavigationLogic();
    }

    // 4. Asynchronous cargo door timer tracking
    if (isDoorOpen && (millis() - doorOpenStartTime >= DOOR_HOLD_TIME)) {
        closeDoor();
    }

    // 5. Upstream Telemetry Packets (1Hz Heartbeat Update)
    sendTelemetryHeartbeat();
}

// ==========================================
// SERIAL INTERCEPT PARSER
// ==========================================
void executeCommand(char cmd) {
    // Erases trailing spaces, tabs, carriage returns, and newlines
    if (cmd == ' ' || cmd == '\n' || cmd == '\r' || cmd == '\t') return;

    // Reset watchdog timer whenever a valid byte crosses the bus
    lastCommandTime = millis();

    // High Priority Emergency Overrides
    if (cmd == 'X') {
        targetDirection = 'S';
        currentMotionState = NORMAL;
        consecutiveThreats = 0;
        stopRobot();
        Serial.println("[ALERT] EMERGENCY SHUTDOWN!");
        return;
    }
    if (cmd == 'O') { openDoor();  return; }
    if (cmd == 'C') { closeDoor(); return; }

    // Navigation Vector Integration
    if (cmd == 'F' || cmd == 'B' || cmd == 'L' || cmd == 'R' || cmd == 'S') {
        if (currentMotionState == NORMAL) {
            targetDirection = cmd;
        }
    }
}

// ==========================================
// STAGGERED SENSOR READING (Round-Robin Optimization)
// ==========================================
void readNextSensor() {
    switch(sensorTurn) {
        case 0:
            distFront = getDistance(TRIG_FRONT, ECHO_FRONT);
            sensorTurn = 1;
            break;
        case 1:
            distLeft = getDistance(TRIG_LEFT, ECHO_LEFT);
            sensorTurn = 2;
            break;
        case 2:
            distRight = getDistance(TRIG_RIGHT, ECHO_RIGHT);
            sensorTurn = 0;
            break;
    }
}

unsigned int getDistance(uint8_t trigPin, uint8_t echoPin) {
    digitalWrite(trigPin, LOW);
    delayMicroseconds(2);
    digitalWrite(trigPin, HIGH);
    delayMicroseconds(10);
    digitalWrite(trigPin, LOW);
    
    long duration = pulseIn(echoPin, HIGH, 15000); // Tightened timeout to 15ms to reduce latency
    if (duration == 0) return 400; // Out-of-range assumed clear
    return duration * 0.034 / 2;
}

// ==========================================
// NAVIGATION & CONSECUTIVE THREAT FILTER
// ==========================================
void processNavigationLogic() {
    // State A: Evading Proximity Threat
    if (currentMotionState == EVADING) {
        if (millis() - escapeManeuverStartTime >= RECOVERY_TIME) {
            currentMotionState = NORMAL;
            consecutiveThreats = 0; // Clear threat counter
            stopRobot();
            Serial.println("[HAZARD] Route Clear. Resuming Host Control.");
        }
        return; // Lock out steering loops until evasion path is executed
    }

    // State B: Software Glitch Guardrail (Frontal Collision Threat Validation)
    if (distFront < CRITICAL_DIST) {
        consecutiveThreats++;
        
        if (consecutiveThreats >= 2) { // Must register threat twice to verify it isn't noise
            currentMotionState = EVADING;
            escapeManeuverStartTime = millis();
            stopRobot();
            Serial.println("[HAZARD] Validated Proximity Threat! Executing Pivot Maneuver.");
            
            if (distLeft >= distRight) { left(); } else { right(); }
        }
        return;
    } else {
        if (consecutiveThreats > 0) consecutiveThreats--; // Slowly cool down counter if path opens
    }

    // State C: Standard Active Navigation Translation
    switch (targetDirection) {
        case 'F': forward();   break;
        case 'B': backward();  break;
        case 'L': left();      break;
        case 'R': right();     break;
        case 'S': stopRobot(); break;
    }
}

// ==========================================
// SYSTEM PROTECTION HOOKS
// ==========================================
void checkFailsafes() {
    if (millis() - lastCommandTime > COMMAND_TIMEOUT) {
        if (targetDirection != 'S') {
            stopRobot();
            targetDirection = 'S';
            currentMotionState = NORMAL;
            consecutiveThreats = 0;
            Serial.println("[ERR] WATCHDOG ACTIVE: Communication Interrupted!");
        }
    }
}

void sendTelemetryHeartbeat() {
    if (millis() - lastStatusTime > TELEMETRY_INTERVAL) {
        lastStatusTime = millis();
        Serial.printf("DIST:%u,%u,%u|STATE:%s\n", 
                      distLeft, distFront, distRight, 
                      (currentMotionState == EVADING) ? "EVADING" : "NORMAL");
    }
}

// ==========================================
// PHYSICAL MOTOR ACTUATIONS
// ==========================================
void forward() {
    digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);
    digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);
    ledcWrite(ENA, MOTOR_SPEED); ledcWrite(ENB, MOTOR_SPEED);
}

void backward() {
    digitalWrite(IN1, LOW);  digitalWrite(IN2, HIGH);
    digitalWrite(IN3, LOW);  digitalWrite(IN4, HIGH);
    ledcWrite(ENA, MOTOR_SPEED); ledcWrite(ENB, MOTOR_SPEED);
}

void left() {
    digitalWrite(IN1, LOW);  digitalWrite(IN2, HIGH);
    digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);
    ledcWrite(ENA, MOTOR_SPEED); ledcWrite(ENB, MOTOR_SPEED);
}

void right() {
    digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);
    digitalWrite(IN3, LOW);  digitalWrite(IN4, HIGH);
    ledcWrite(ENA, MOTOR_SPEED); ledcWrite(ENB, MOTOR_SPEED);
}

void stopRobot() {
    digitalWrite(IN1, LOW);  digitalWrite(IN2, LOW);
    digitalWrite(IN3, LOW);  digitalWrite(IN4, LOW);
    ledcWrite(ENA, 0);       ledcWrite(ENB, 0);
}

// ==========================================
// SERVO CARGO CONTROL
// ==========================================
void openDoor() {
    if (!isDoorOpen) {
        Serial.println("[CARGO] Compartment Unlocked.");
        doorServo.write(constrain(DOOR_OPEN, 0, 180)); 
        isDoorOpen = true;
        doorOpenStartTime = millis();
    }
}

void closeDoor() {
    if (isDoorOpen) {
        doorServo.write(constrain(DOOR_CLOSED, 0, 180));
        isDoorOpen = false;
        Serial.println("[CARGO] Compartment Locked.");
    }
}
