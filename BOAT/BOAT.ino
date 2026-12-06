/*
 * Skid-Steer Go-Kart ESP32-S3 Motor Controller Master
 * Mode: P-Loop Electronic Differential with Slack Filtering
 */

#include <Arduino.h>
#include <VescUart.h>

// ==========================================
// 1. MASTER CONTROL SWITCHES
// ==========================================
const float MAX_ERPM = 7000.0;           
const float MAX_CURRENT = 100.0;         

// Lower P_GAIN prevents the system from violently overreacting to the belt slack
const float P_GAIN = 0.015; 

// The maximum amount of Amps the system is allowed to jump per tick.
// This physically prevents "oscillation shaking" because it forces power to glide.
const float MAX_AMP_JUMP = 2.0; 

// Exponential Moving Average filter (0.0 to 1.0). 
// Lower = smoother/more averaged. Higher = faster/more raw.
const float EMA_ALPHA = 0.15; 

// ==========================================
// 2. PIN CONFIGURATIONS
// ==========================================
const int DASH_RX_PIN = 14; 
const int DASH_TX_PIN = 13; 

VescUart vesc1; 
VescUart vesc2;
VescUart vesc3;
VescUart vesc4;

const int VESC_ID_FR = 1; 
const int VESC_ID_FL = 2; 
const int VESC_ID_RR = 3; 
const int VESC_ID_RL = 4; 

// YOU MUST SET THESE! Look at your serial monitor when rolling forward. 
// If a wheel reads negative, set it to true here!
const bool INVERT_FR = false; 
const bool INVERT_FL = false; 
const bool INVERT_RR = false; 
const bool INVERT_RL = false; 

// ==========================================
// 3. VEHICLE PHYSICS & DYNAMICS
// ==========================================
float targetERPM_L = 0.0; 
float targetERPM_R = 0.0; 

// Averaged (Smoothed) RPMs
float smooth_rpm_1 = 0.0;
float smooth_rpm_2 = 0.0;
float smooth_rpm_3 = 0.0;
float smooth_rpm_4 = 0.0;

float cmdAmps_L = 0.0;
float cmdAmps_R = 0.0;

int dashSteer = 0;
int dashThrottle = 0;
int dashRev = 0;
int dashEStop = 0; 
bool spinalCordConnected = false;
bool eStopActive = false;

unsigned long lastTelemetryTime = 0;
const unsigned long TELEMETRY_INTERVAL = 50; 

unsigned long lastSpinalHeartbeat = 0;
const unsigned long SPINAL_TIMEOUT_MS = 250; 
char dashBuffer[128];
int bufferIndex = 0;

void setup() {
  delay(2000); 
  Serial.begin(115200);
  
  // Reverting exactly back to the pins that worked!
  Serial1.begin(115200, SERIAL_8N1, 17, 18); 
  vesc1.setSerialPort(&Serial1);
  vesc2.setSerialPort(&Serial1);
  vesc3.setSerialPort(&Serial1);
  vesc4.setSerialPort(&Serial1);
  
  // Dashboard Connection
  Serial2.setRxBufferSize(1024);
  Serial2.begin(115200, SERIAL_8N1, DASH_RX_PIN, DASH_TX_PIN);
  
  Serial.println("\n--- SKID-STEER KART MASTER ONLINE ---");
}

void loop() {
  unsigned long now = millis();

  // --- 1. DASHBOARD PARSING ---
  while (Serial2.available()) {
    char c = Serial2.read();
    
    if (c == '\n') { 
      dashBuffer[bufferIndex] = '\0';
      int pSteer, pThr, pRev, pEstop;
      
      if (sscanf(dashBuffer, "STEER:%d | THR:%d | REV:%d | ESTOP:%d", 
                 &pSteer, &pThr, &pRev, &pEstop) == 4) {
          dashSteer = pSteer;
          dashThrottle = pThr;
          dashRev = pRev;
          dashEStop = pEstop;
          lastSpinalHeartbeat = now;
      }
      bufferIndex = 0; 
    } 
    else if (c != '\r') { 
      if (bufferIndex < 127) dashBuffer[bufferIndex++] = c; 
    }
  }

  spinalCordConnected = (now - lastSpinalHeartbeat <= SPINAL_TIMEOUT_MS);
  eStopActive = (!spinalCordConnected) || (dashEStop == 1);

  // --- 2. TELEMETRY & PHYSICS LOOP ---
  if (now - lastTelemetryTime >= TELEMETRY_INTERVAL) {
    lastTelemetryTime = now;
    
    // Poll VESC CAN network
    float raw1 = 0, raw2 = 0, raw3 = 0, raw4 = 0;
    
    if (vesc1.getVescValues(VESC_ID_FR)) raw1 = INVERT_FR ? -vesc1.data.rpm : vesc1.data.rpm;
    if (vesc2.getVescValues(VESC_ID_FL)) raw2 = INVERT_FL ? -vesc2.data.rpm : vesc2.data.rpm;
    if (vesc3.getVescValues(VESC_ID_RR)) raw3 = INVERT_RR ? -vesc3.data.rpm : vesc3.data.rpm;
    if (vesc4.getVescValues(VESC_ID_RL)) raw4 = INVERT_RL ? -vesc4.data.rpm : vesc4.data.rpm;

    // Apply EMA Filter to ignore the belt slack spikes
    smooth_rpm_1 = (EMA_ALPHA * raw1) + ((1.0 - EMA_ALPHA) * smooth_rpm_1);
    smooth_rpm_2 = (EMA_ALPHA * raw2) + ((1.0 - EMA_ALPHA) * smooth_rpm_2);
    smooth_rpm_3 = (EMA_ALPHA * raw3) + ((1.0 - EMA_ALPHA) * smooth_rpm_3);
    smooth_rpm_4 = (EMA_ALPHA * raw4) + ((1.0 - EMA_ALPHA) * smooth_rpm_4);

    // Use front wheels for the P-Loop reference
    float live_rpm_R = smooth_rpm_1;
    float live_rpm_L = smooth_rpm_2;

    if (eStopActive) {
      cmdAmps_L = 0.0;
      cmdAmps_R = 0.0;
      vesc1.setCurrent(0.0, VESC_ID_FR);
      vesc2.setCurrent(0.0, VESC_ID_FL);
      vesc3.setCurrent(0.0, VESC_ID_RR);
      vesc4.setCurrent(0.0, VESC_ID_RL);
    } 
    else {
      float activeThrottle = (float)dashThrottle;
      if (dashRev == 1 && activeThrottle > 0) activeThrottle = -activeThrottle;

      // Calculate Target RPMs (Velocity limit)
      float throttleRPM = (activeThrottle / 100.0) * MAX_ERPM;
      float steerRPM    = ((float)dashSteer / 100.0) * (MAX_ERPM * 0.5); 

      // If reversing, flip steering math to feel natural
      if (activeThrottle < 0) steerRPM = -steerRPM;

      targetERPM_L = throttleRPM + steerRPM;
      targetERPM_R = throttleRPM - steerRPM;

      // Dynamic Amp Limit (Soft Jump)
      float inputMagnitude = max(abs(activeThrottle), abs((float)dashSteer));
      float dynamicAmpLimit = (inputMagnitude / 100.0) * MAX_CURRENT;

      // P-Loop Math with smoothed RPMs
      float error_L = targetERPM_L - live_rpm_L;
      float error_R = targetERPM_R - live_rpm_R;

      float rawCmd_L = error_L * P_GAIN;
      float rawCmd_R = error_R * P_GAIN;

      // 1. Hard Clamp to throttle input
      rawCmd_L = constrain(rawCmd_L, -dynamicAmpLimit, dynamicAmpLimit);
      rawCmd_R = constrain(rawCmd_R, -dynamicAmpLimit, dynamicAmpLimit);

      // 2. Slew Rate Limiter (Prevents the jerking!)
      if (rawCmd_L > cmdAmps_L + MAX_AMP_JUMP) cmdAmps_L += MAX_AMP_JUMP;
      else if (rawCmd_L < cmdAmps_L - MAX_AMP_JUMP) cmdAmps_L -= MAX_AMP_JUMP;
      else cmdAmps_L = rawCmd_L;

      if (rawCmd_R > cmdAmps_R + MAX_AMP_JUMP) cmdAmps_R += MAX_AMP_JUMP;
      else if (rawCmd_R < cmdAmps_R - MAX_AMP_JUMP) cmdAmps_R -= MAX_AMP_JUMP;
      else cmdAmps_R = rawCmd_R;

      // Hardware Execution
      vesc1.setCurrent(INVERT_FR ? -cmdAmps_R : cmdAmps_R, VESC_ID_FR);
      vesc2.setCurrent(INVERT_FL ? -cmdAmps_L : cmdAmps_L, VESC_ID_FL);
      vesc3.setCurrent(INVERT_RR ? -cmdAmps_R : cmdAmps_R, VESC_ID_RR);
      vesc4.setCurrent(INVERT_RL ? -cmdAmps_L : cmdAmps_L, VESC_ID_RL);
    }

    // Telemetry Output
    const char* statusStr = "(Safe)";
    if (!spinalCordConnected) statusStr = "(NO CORD)";
    else if (dashEStop == 1) statusStr = "(ESTOP)";
    
    int rpm1 = (int)(round(raw1 / 10.0) * 10);
    int rpm2 = (int)(round(raw2 / 10.0) * 10);
    int rpm3 = (int)(round(raw3 / 10.0) * 10);
    int rpm4 = (int)(round(raw4 / 10.0) * 10);
    
    Serial.printf("%s ST:%d TH:%d | RPM: 1:%d 2:%d 3:%d 4:%d | CMD_L:%.0fA CMD_R:%.0fA\n",
                  statusStr, dashSteer, dashThrottle, 
                  rpm1, rpm2, rpm3, rpm4,
                  cmdAmps_L, cmdAmps_R);
  }
}