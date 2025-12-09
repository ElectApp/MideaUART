#include "ApplianceBase.h"
#include "Log.h"
#ifdef ARDUINO_ARCH_ESP32
#include <WiFi.h>
#else
#include <ESP8266WiFi.h>
#endif

namespace dudanov {
namespace midea {

static const char *TAG = "ApplianceBase";

ResponseStatus ApplianceBase::Request::callHandler(const Frame &frame) {
  if (!frame.hasType(this->requestType))
    return ResponseStatus::RESPONSE_WRONG;
  if (this->onData == nullptr)
    return RESPONSE_OK;
  return this->onData(frame.getData());
}

bool ApplianceBase::FrameReceiver::read(Stream *stream) {
  while (stream->available()) {
    const uint8_t data = stream->read();
    const uint8_t length = this->m_data.size();
    if (length == OFFSET_START && data != START_BYTE)
      continue;
    if (length == OFFSET_LENGTH && data <= OFFSET_DATA) {
      this->m_data.clear();
      continue;
    }
    this->m_data.push_back(data);
    if (length > OFFSET_DATA && length >= this->m_data[OFFSET_LENGTH]) {
      if (this->isValid())
        return true;
      this->m_data.clear();
    }
  }
  return false;
}

void ApplianceBase::setup() {
  this->m_timerManager.registerTimer(this->m_periodTimer);
  this->m_timerManager.registerTimer(this->m_responseTimer);
  this->m_timerManager.registerTimer(this->m_networkTimer);
  this->m_networkTimer.setCallback([this](Timer *timer) {
    if(this->m_networkUpdater) this->m_sendNetworkNotify();
    timer->reset();
  });
  //Delay for waiting controller ready
  this->m_timerManager.registerTimer(this->m_readyTimer);
  this->m_readyTimer.setCallback([this](Timer *timer) {
    //Ready
    this->m_ready = true;
    //First Time
    this->m_networkTimer.start(1*60*1000);
    this->m_networkTimer.call();
    this->m_setup();
    this->m_onIdle(); //Get status
    //Disable
    timer->stop();
  });
  this->m_readyTimer.start(5000);
}

void ApplianceBase::loop() {
  // Timers task
  m_timerManager.task();
  // Ready?
  if(!this->m_ready) return;
  // Loop for appliances
  m_loop();
  // Frame receiving
  while (this->m_receiver.read(this->m_stream)) {
    this->m_protocol = this->m_receiver.getProtocol();
    LOG_D(TAG, "RX: %s", this->m_receiver.toString().c_str());
    this->m_handler(this->m_receiver);
    this->m_receiver.clear();
  }
  if (this->m_isBusy || this->m_isWaitForResponse())
    return;
  if (this->m_queue.empty()) {
    this->m_onIdle();
    return;
  }
  this->m_request = this->m_queue.front();
  this->m_queue.pop_front();
  LOG_D(TAG, "Getting and sending a request from the queue...");
  this->m_sendRequest(this->m_request);
  if (this->m_request->onData != nullptr) {
    this->m_resetAttempts();
    this->m_resetTimeout();
  } else {
    this->m_destroyRequest();
  }
}

void ApplianceBase::m_handler(const Frame &frame) {
  uint8_t ftype = frame.getType();
  uint8_t code = 0;
  uint8_t did = 0;
  #ifdef MD_DEBUG_EN
    this->printHexArray("RX", frame.data(), frame.size());
  #endif
  //Check response from request
  if (this->m_isWaitForResponse()) {
    auto result = this->m_request->callHandler(frame);
    did = frame.getDataID();
    if (result != RESPONSE_WRONG) {
      if (result == RESPONSE_OK) {
        did = frame.getDataID();
        if (this->m_request->onSuccess != nullptr) this->m_request->onSuccess();
        this->m_destroyRequest();
      } else {
        code = 3;
        this->m_resetAttempts();
        this->m_resetTimeout();
      }
      if(this->m_result_cb != nullptr) this->m_result_cb(ftype, code, did);
      return;
    } else {
      code = 2;
      //if(this->m_result_cb != nullptr) this->m_result_cb(ftype, 2, did);
    }
  }

  //Get request from controller
  switch (ftype)
  {
  case NETWORK_NOTIFY: // ignoring responses on network notifies
    break;
  
  case QUERY_NETWORK: //Controller request a network status.
    this->m_sendNetworkNotify(QUERY_NETWORK);
    break;
  
  case NETWORK_RESET: //User pressed LED button on remote 7 items
    this->m_sendForShowAP();
    break;
  
  case DEVICE_QUERY:
  case FTYPE_04:
  case FTYPE_05:
    //Skip process, if period > 5000 ms. Because it might collide with other request frame. like interval query status (0x03 0x41).
    if(this->getPeriod() > 5000) this->m_onResponse(frame);
    break;

  case GET_ELECTRONIC_ID:
    #ifdef MD_DEBUG_EN
      Serial.printf("ELECTRONIC_ID: app=%02X, protocol=%02X\n", frame.getAppType(), this->m_protocol);
    #endif
    break;
  }
  //Callback
  if(this->m_result_cb != nullptr) this->m_result_cb(ftype, code, did);
  this->m_onRequest(frame);
}

static uint8_t getSignalStrength() {
  const int32_t dbm = WiFi.RSSI();
  if (dbm > -63)
    return 4;
  if (dbm > -75)
    return 3;
  if (dbm > -88)
    return 2;
  return 1;
}

void ApplianceBase::m_sendNetworkNotify(FrameType msgType) {
  NetworkNotifyData notify{};
  notify.setConnected(WiFi.isConnected());
  notify.setSignalStrength(getSignalStrength());
  notify.setIP(WiFi.localIP());
  notify.appendCRC();
  if (msgType == NETWORK_NOTIFY) {
    LOG_D(TAG, "Enqueuing a DEVICE_NETWORK(0x0D) notification...");
    this->m_queueNotify(msgType, std::move(notify));
  } else {
    LOG_D(TAG, "Answer to QUERY_NETWORK(0x63) request...");
    this->m_sendFrame(msgType, std::move(notify));
  }
}

void ApplianceBase::m_sendForShowAP() {
  FrameData data {0, 0, 0, 0, 0x03, 0x03, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
  LOG_D(TAG, "Answer to NETWORK_RESET(0x64) request...");

  //Insert to pending request list (AP icon may be not show because it will send in 300ms later)
  //this->m_queueRequestPriority(NETWORK_RESET, std::move(data));

  // Must reply now! for showing "AP" in immediately before Wi-Fi module restart.
  this->m_sendFrame(NETWORK_RESET, std::move(data));

  // Same result
  // const uint8_t data[] = {0xAA, 0x1E, 0xAC, 0xB2, 0, 0, 0, 0, 0x02, 0x64, 0, 0, 0, 0, 0x03, 0x03, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0x18};
  // this->m_sendFrameRaw(&data[0], sizeof(data));
}

void ApplianceBase::m_frameEcho(const Frame &frame) {
  this->m_sendFrameRaw(frame.data(), frame.size());
}

void ApplianceBase::m_getElectronicID() {
  const uint8_t data[] = {0xAA, 0x0B, 0xFF, 0xF4, 0x00, 0x00, 0x01, 0x00, 0x00, 0x07, 0x00, 0xFA};
  this->m_sendFrameRaw(&data[0], sizeof(data));
}

void ApplianceBase::m_resetTimeout() {
  this->m_responseTimer.setCallback([this](Timer *timer) {
    LOG_D(TAG, "Response timeout...");
    if (!--this->m_remainAttempts) {
      if(this->m_result_cb != nullptr) this->m_result_cb((uint8_t)this->m_request->requestType, 1, 0);

      if (this->m_request->onError != nullptr)
        this->m_request->onError();
      this->m_destroyRequest();
      return;
    }
    LOG_D(TAG, "Sending request again. Attempts left: %d...", this->m_remainAttempts);
    this->m_sendRequest(this->m_request);
    this->m_resetTimeout();
  });
  this->m_responseTimer.start(this->m_timeout);
}

void ApplianceBase::m_destroyRequest() {
  LOG_D(TAG, "Destroying the request...");
  this->m_responseTimer.stop();
  delete this->m_request;
  this->m_request = nullptr;
}

void ApplianceBase::m_sendFrame(FrameType type, const FrameData &data) {
  Frame frame(this->m_appType, this->m_protocol, type, data);
  this->m_sendFrameRaw(frame.data(), frame.size());
  /*
  LOG_D(TAG, "TX: %s", frame.toString().c_str());
  this->m_stream->write(frame.data(), frame.size());
  this->m_isBusy = true;
  this->m_periodTimer.setCallback([this](Timer *timer) {
    this->m_isBusy = false;
    timer->stop();
  });
  this->m_periodTimer.start(this->m_period);
  */
}

void ApplianceBase::m_sendFrameRaw(const uint8_t* data, uint16_t len) {
  #ifdef MD_DEBUG_EN
    this->printHexArray("TX", data, len);
    // Serial.printf("m_period=%u\n", this->m_period);
  #endif

  this->m_stream->write(data, len);
  this->m_isBusy = true;
  this->m_periodTimer.setCallback([this](Timer *timer) {
    this->m_isBusy = false;
    timer->stop();
  });
  this->m_periodTimer.start(this->m_period);
}

// void ApplianceBase::resetPeriodTimer(uint32_t t) {
//   this->m_periodTimer.stop();
// }

void ApplianceBase::printHexArray(String key, const uint8_t *d, uint16_t len) {
  // Frame filter
  #ifdef MD_DEBUG_CTRL_ONLY
    if(len < 30) return;
    bool ok = d[10]==0x40 || d[10]==0xC0;
    if(!ok) return;
    key += "=";
  #else
    key += "[" + String(len) + "]=";
  #endif
  Serial.print(key);
  for (unsigned short i = 0; i < len; i++) {
    String v = String(d[i], HEX);
    if (v.length() < 2) {
      v = "0" + v;
    }
    v += " ";
    v.toUpperCase();
    Serial.print(v);
  }
  Serial.println();
}

void ApplianceBase::m_queueRequest(FrameType type, FrameData data, ResponseHandler onData, Handler onSuccess, Handler onError) {
  LOG_D(TAG, "Enqueuing the request...");
  this->m_queue.push_back(new Request{std::move(data), std::move(onData), std::move(onSuccess), std::move(onError), type});
}

void ApplianceBase::m_queueRequestPriority(FrameType type, FrameData data, ResponseHandler onData, Handler onSuccess, Handler onError) {
  LOG_D(TAG, "Priority request queuing...");
  this->m_queue.push_front(new Request{std::move(data), std::move(onData), std::move(onSuccess), std::move(onError), type});
  //Clear timer for send request now!
  // this->m_periodTimer.stop();
  // this->m_periodTimer.call();
  if(this->m_periodTimer.isEnabled()) {
    this->m_periodTimer.forceUpdate(200);
    //this->m_periodTimer.start(300);
  }
}

void ApplianceBase::setBeeper(bool value) {
  LOG_D(TAG, "Turning %s beeper feedback...", value ? "ON" : "OFF");
  this->m_beeper = value;
}

} // namespace midea
} // namespace dudanov
