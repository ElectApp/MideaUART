#include <Arduino.h>
#include <AirConditioner.h>

#define CU16(x)         ((uint16_t)x)

using namespace dudanov::midea::ac;

AirConditioner ac;

// Example how can change work mode easily
static inline void switchMode(Mode mode) {
  Control control;
  control.mode = mode;
  ac.control(control);
}

// Example how can change mode and temp in same time
static inline void changeState(Mode mode, float targetTemp) {
  Control control;
  control.mode = mode;
  control.targetTemp = targetTemp;
  ac.control(control);
}

// Example how can change power state
static inline void setPowerState(bool state) {
  ac.setPowerState(state);
}

// Example how can change mode to AUTO and set target temp to 25C
static inline void changeAuto25() {
  Control control;
  control.mode = Mode::MODE_AUTO;
  control.targetTemp = 25.0f;
  ac.control(control);
}

// Here you may get new properties states
void onStateChange() {
  float setTemp = ac.getTargetTemp();
  float inTemp = ac.getIndoorTemp();
  uint16_t mode = CU16(ac.getMode());
  uint16_t preset = CU16(ac.getPreset());
  uint16_t swing = CU16(ac.getSwingMode());
  uint16_t fan = CU16(ac.getFanMode());
  uint16_t errCode = CU16(ac.getErrorCode());
  Serial.printf("setTemp: %.1f, inTemp: %.1f, mode: %u, preset: %u, swing: %u, fanSpeed: %u, errorCode: %u\n", setTemp, inTemp, mode, preset, swing, fan, errCode);
}

//Code: 0=Success, 1=Timeout, 2=FrameError
void onResultCallback(uint8_t frameType, uint8_t code, uint8_t id) {
  static uint16_t errCnt = 0;
  if(code>0) {
    errCnt++;
    Serial.printf("Communication Error: %u with frame type=\n", code, frameType);
  }

  //ID
  switch(id) {
    case 0xC0: MD_ST_CNT++; break; //Status
    case 0xC1: MD_PW_CNT++; break; //Power Info
  }  
  //Check
  switch(frameType) {
    case 2: //Write (Control) 
    //Back to previously
    if(code>0) onStateChange();
    break;
    
    case 3: //Read
    break;

    case 100: //Network reset
    break;
  }

}

void setup() {
  Serial.begin(9600);

  Serial1.begin(9600);     // set serial baudrate to 9600 8N1
  ac.setStream(&Serial1);  // set stream serial interface
  ac.addOnStateCallback(onStateChange); // add callback
  ac.setResultCallback(onResultCallback);
  ac.setup();
}

void loop() {
  ac.loop();
}
