#include <Arduino.h>
#include <Bluepad32.h>

ControllerPtr myControllers[BP32_MAX_GAMEPADS];

// UART pins connecting the Dashboard ESP32 to the Hull ESP32
const int TX_PIN = 35; // Corrected back to 35!
const int RX_PIN = 36; // Corrected back to 36!

// Physical Switch Pins
const int ESTOP_PIN = 5;
const int REV_PIN = 7;

HardwareSerial DashSerial(2);

void onConnectedController(ControllerPtr ctl) {
    for (int i = 0; i < BP32_MAX_GAMEPADS; i++) {
        if (myControllers[i] == nullptr) {
            myControllers[i] = ctl;
            printf("[DEBUG] Controller CONNECTED at index %d (Model: %s)\n", i, ctl->getModelName().c_str());
            break;
        }
    }
}

void onDisconnectedController(ControllerPtr ctl) {
    for (int i = 0; i < BP32_MAX_GAMEPADS; i++) {
        if (myControllers[i] == ctl) {
            myControllers[i] = nullptr;
            printf("[DEBUG] Controller DISCONNECTED from index %d\n", i);
            break;
        }
    }
}

// Maps an input with a deadzone to an Exponential Curve for ultra-smooth low-speed control
int applyDeadzoneAndExpo(int rawInput, int deadzone) {
    if (abs(rawInput) <= deadzone) {
        return 0; // Blank zone
    } 
    
    // 1. Scale the remaining throw to 1-100
    float linearValue = 0;
    if (rawInput > deadzone) {
        linearValue = map(rawInput, deadzone + 1, 100, 1, 100);
    } else {
        linearValue = map(rawInput, -100, -(deadzone + 1), -100, -1);
    }

    // 2. Apply Exponential Curve (Power of 1.6)
    // This makes the first 30% of the trigger pull very gentle, but still hits 100% at the end.
    int sign = (linearValue > 0) ? 1 : -1;
    float expoValue = pow(abs(linearValue) / 100.0, 1.6) * 100.0;
    
    return round(expoValue) * sign;
}

void setup() {
    Serial.begin(115200);
    delay(1000); // Brief pause so Serial Monitor catches startup messages
    
    printf("\n--- DASHBOARD XBOX TRANSLATOR STARTING ---\n");
    
    pinMode(ESTOP_PIN, INPUT_PULLUP);
    pinMode(REV_PIN, INPUT_PULLUP);
    
    DashSerial.begin(115200, SERIAL_8N1, RX_PIN, TX_PIN);
    printf("[DEBUG] DashSerial initialized on RX:%d, TX:%d at 115200 baud\n", RX_PIN, TX_PIN);
    
    BP32.setup(&onConnectedController, &onDisconnectedController);
    BP32.enableVirtualDevice(false);
    printf("[DEBUG] Bluepad32 ready (Firmware: %s). Waiting for controller...\n", BP32.firmwareVersion());
}

void loop() {
    BP32.update();
    
    bool hasController = false;
    int steer = 0;
    int throttle = 0;
    
    // Read Dashboard Switches (Standard orientation)
    int rev = (digitalRead(REV_PIN) == LOW) ? 1 : 0;
    int estop = digitalRead(ESTOP_PIN); 
    
    for (int i = 0; i < BP32_MAX_GAMEPADS; i++) {
        if (myControllers[i] != nullptr && myControllers[i]->isConnected()) {
            hasController = true;
            ControllerPtr ctl = myControllers[i];
            
            // 1. STEERING (5% Deadzone)
            int rawSteer = map(ctl->axisX(), -512, 511, -100, 100);
            steer = applyDeadzoneAndExpo(rawSteer, 5); 
            
            // 2. THROTTLE / REVERSE TRIGGER (5% Deadzone)
            int rightTrigger = map(ctl->throttle(), 0, 1023, 0, 100);
            int leftTrigger = map(ctl->brake(), 0, 1023, 0, 100);
            
            if (ctl->r1()) rightTrigger = 100;
            if (ctl->l1()) leftTrigger = 100;
            
            int rawThrottle = 0;
            if (rightTrigger > 0) {
                rawThrottle = rightTrigger; 
            } else if (leftTrigger > 0) {
                rawThrottle = -leftTrigger; 
            }
            
            throttle = applyDeadzoneAndExpo(rawThrottle, 5);
            
            // 3. REVERSE BUTTON OVERRIDE
            if (ctl->a()) {
                rev = 1; 
            }
            break; 
        }
    }
    
    static unsigned long lastSend = 0;
    // Transmit instantly at 50Hz (20ms) to eliminate latency
    if (millis() - lastSend > 20) { 
        lastSend = millis();
        
        if (hasController) {
            DashSerial.printf("STEER:%d | THR:%d | REV:%d | ESTOP:%d\n", steer, throttle, rev, estop);
        } else {
            DashSerial.printf("STEER:0 | THR:0 | REV:0 | ESTOP:%d\n", estop);
        }
    }

    // Print status and debug info to Serial Monitor every 250ms (4Hz) so it stays readable
    static unsigned long lastDebug = 0;
    if (millis() - lastDebug > 250) {
        lastDebug = millis();
        if (hasController) {
            printf("[CONNECTED] Sending -> STEER:%d | THR:%d | REV:%d | ESTOP:%d\n", steer, throttle, rev, estop);
        } else {
            printf("[NOT CONNECTED] Waiting for Xbox controller... | Sending -> STEER:0 | THR:0 | REV:0 | ESTOP:%d\n", estop);
        }
    }
    delay(10); 
}