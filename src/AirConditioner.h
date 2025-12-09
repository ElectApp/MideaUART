#pragma once
#include <Arduino.h>
#include "ApplianceBase.h"
#include "Capabilities.h"
#include "StatusData.h"
#include "Helpers.h"

namespace dudanov {
namespace midea {
namespace ac {

// Air conditioner control command
struct Control {
  Optional<float> targetTemp{};
  Optional<Mode> mode{};
  Optional<Preset> preset{};
  Optional<FanMode> fanMode{};
  Optional<SwingMode> swingMode{};
};

class AirConditioner : public ApplianceBase {
 public:
  AirConditioner() : ApplianceBase(AIR_CONDITIONER) {}
  void m_setup() override;
  void m_onIdle() override { 
    if(!this->m_AutoReadStatus) return;
    this->m_getStatus();
  }
  void control(const Control &control);
  void setPowerState(bool state);
  bool getPowerState() const { return this->m_mode != Mode::MODE_OFF; }
  void togglePowerState() { this->setPowerState(this->m_mode == Mode::MODE_OFF); }
  float getTargetTemp() const { return this->m_targetTemp; }
  float getIndoorTemp() const { return this->m_indoorTemp; }
  float getOutdoorTemp() const { return this->m_outdoorTemp; }
  float getIndoorHum() const { return this->m_indoorHumidity; }
  float getPowerUsage() const { return this->m_powerUsage; }
  Mode getMode() const { return this->m_mode; }
  SwingMode getSwingMode() const { return this->m_swingMode; }
  FanMode getFanMode() const { return this->m_fanMode; }
  Preset getPreset() const { return this->m_preset; }
  const Capabilities &getCapabilities() const { return this->m_capabilities; }
  void displayToggle() { this->m_displayToggle(); }

  uint8_t getErrorCode() const { return this->m_errorCode; }
  uint8_t getLight() const { return this->m_light; } //true = Display ON, false = Display OFF

  void queryStatus() {
    this->m_getStatus();
  }

  void queryPowerUsage() {
    this->m_getPowerUsage();
  }

  void checkCapabilities() {
    this->m_getCapabilities();
  }

  void setAutoReadStatus(bool en) {
    this->m_AutoReadStatus = en;
  }

  void setAutoReadPowerUsage(bool en) {
    this->m_AutoReadPowerUsage = en;
  }

  void m_onResponse(const Frame &frame) override {
    uint8_t ftype = frame.getType();
    uint8_t did = frame.getDataID();
    FrameData fdata = frame.getData();
    #ifdef MD_DEBUG_EN
      Serial.printf("m_onResponse: ftype=%02X, did=%02X\n", ftype, did);
    #endif
    switch (ftype)
    {

      case 0x04:
        if(did == 0xA1){
          this->forceQueryStatus(0x04A1);
        }
      break;

      case 0x05:
        if(did == 0xA0){
          this->forceQueryStatus(0x05A0);
        }
      break;

      case 0x03:
        #ifdef MD_DEBUG_EN
          Serial.println("Updating status...");
        #endif
        this->m_readStatus(fdata);
      break;

    // case 0x04:
    //   if(did == 0xA1 && frame.size()>=20) {
    //     float indoor = float(fdata.getValue(13) - 50) / 2;
    //     float outdoor = float(fdata.getValue(14) - 50) / 2;
    //     #ifdef MD_DEBUG_EN
    //       Serial.printf("0x04: indoorTemp=%.1f, outdoorTemp=%.1f\n", indoor, outdoor);
    //     #endif
    //     if((indoor != this->m_indoorTemp) || (outdoor != this->m_outdoorTemp)) {
    //       this->m_indoorTemp = indoor;
    //       this->m_outdoorTemp = outdoor;
    //       #ifdef MD_DEBUG_EN
    //         Serial.println("sendUpdate from on_Response...");
    //       #endif
    //       this->sendUpdate();
    //     }
        
    //   } else {
    //     #ifdef MD_DEBUG_EN
    //       Serial.printf("0x04: Unknown frame\n");
    //     #endif
    //   }
    //   break;
    
    }
  }
 
 protected:
  
  void m_getPowerUsage();
  void m_getCapabilities();
  void m_getStatus();
  void m_setStatus(StatusData status);
  void m_displayToggle();
  ResponseStatus m_readStatus(FrameData data);
  Capabilities m_capabilities{};
  Timer m_powerUsageTimer;
  float m_indoorHumidity{};
  float m_indoorTemp{};
  float m_outdoorTemp{};
  float m_targetTemp{};
  float m_powerUsage{};
  Mode m_mode{Mode::MODE_OFF};
  Preset m_preset{Preset::PRESET_NONE};
  FanMode m_fanMode{FanMode::FAN_AUTO};
  SwingMode m_swingMode{SwingMode::SWING_OFF};
  Preset m_lastPreset{Preset::PRESET_NONE};
  StatusData m_status{};
  bool m_sendControl{};

  uint8_t m_errorCode{0};
  uint8_t m_light{0};

  // Loop flag
  bool m_AutoReadStatus = true;
  // Power usage flag
  bool m_AutoReadPowerUsage = true;

  //Force query status
  void forceQueryStatus(uint16_t fromId) {
    #ifdef MD_DEBUG_EN
      Serial.printf("forceQueryStatus from %04X\n", fromId);
    #endif
    QueryStateData qdata{};
    this->m_queueRequestPriority(FrameType::DEVICE_QUERY, std::move(qdata));
    //this->m_sendFrame(FrameType::DEVICE_QUERY, std::move(qdata));
  }

  uint8_t m_ctrlCnt = 0;
  
};

}  // namespace ac
}  // namespace midea
}  // namespace dudanov
