#include "src/HeptaSat.h"
#include "src/drv/air_quality_mp503.h"
#include "src/drv/bme280_bosch.h"
#include "PMS.h"

HeptaCdh cdh;
HeptaCom com;
HeptaEps eps;
HeptaSensor sensor;

const int myleds[] = { 25, 29, 24 };
const int LED_COUNT = 3;
int i = 0;
void ledCycle();

// Integrar GPS, BME280, Air Quality, PMSA0003
#define GPS_ENABLED 1
#define PMS_ENABLED 0
#define AQ_ENABLED 0
#define BME_ENABLED 0

// Set to 1 to talk to the PMSA003 over SoftwareSerial instead of the
// RP2350's hardware Serial2 (UART1). Serial2 on kPmTxPin/kPmRxPin below
// is the normal choice (GP8/GP9 are a valid UART1 TX/RX pair and free on
// this board); flip this on only if the sensor needs to move to pins that
// aren't a valid hardware UART pair.
#define PMS_USE_SOFTWARE 1

// ===== PM sensor UART settings =====
constexpr uint8_t kPmTxPin = 8;
constexpr uint8_t kPmRxPin = 9;
constexpr uint32_t kPmBaud = 9600;

#if PMS_USE_SOFTWARE
#include <SoftwareSerial.h>
SoftwareSerial pmsSerial(kPmRxPin, kPmTxPin);  // SoftwareSerial(rxPin, txPin)
PMS pms(pmsSerial);
#else
PMS pms(Serial2);  // Uses hardware UART1 via Serial2
#endif
PMS::DATA pmsData;

// ===== Air Quality Sensor =====
AirQualityMp503 air_quality;  // Uses HEPTA-SAT ADC
AirQualityMp503::QualityLevel aq_level;
constexpr uint8_t kUserChannel = 1;  // set to 1, 2, or 3
constexpr uint8_t kMcp3208CsPin = 17;
constexpr uint8_t kWarmupSeconds = 0;  //20; // Not used for now...
constexpr uint8_t mcp_channel_from_user(uint8_t user) {
  return static_cast<uint8_t>(4 + user);
}
const char *air_quality_to_string(AirQualityMp503::QualityLevel level);

// ==== BME280 Temp Pressure Humidity ====
Bme280 bme;  // Uses I2C
constexpr uint8_t i2c_sda_pin = 6;
constexpr uint8_t i2c_scl_pin = 7;
struct BmeReading {
  float temp_c = 0.0f;
  float hum_pct = 0.0f;
  float press_hpa = 0.0f;

  bool update(Bme280 &sensor) {
    return sensor.read(&temp_c, &hum_pct, &press_hpa);
  }
};
BmeReading bme_data;

// ============================================================
// SETUP
// ============================================================
void halt();
void setup_pm25_sensor();
void setup_air_quality_sensor();
void setup_bme280_sensor();
void setup() {
  cdh.begin();
  com.begin();
  eps.init();
  eps.switch_3V3_on();
  sensor.begin();

  cdh.println("Sensors initializing...");
  for (int i = 0; i < LED_COUNT; i++) {
    pinMode(myleds[i], OUTPUT);
  }

  delay(2000);
  setup_pm25_sensor();
  setup_air_quality_sensor();
  setup_bme280_sensor();
  cdh.println("Sensors initialized, begginninign in 1 second.");
  delay(1000);
}

void loop() {
  // PMSA0003
  ledCycle();
  cdh.println("HK");
  if (PMS_ENABLED) {
    // if (pms.read(pmsData)) {...}
    // pms.wakeUp();
    pms.requestRead();
    if (pms.readUntil(pmsData)) {
      cdh.printf("PM 1.0, 2.5, 10.0 (ug/m3): %u, %u, %u\n", pmsData.PM_AE_UG_1_0, pmsData.PM_AE_UG_2_5, pmsData.PM_AE_UG_10_0);
      // cdh.printf("PM 2.5 (ug/m3): %u\n", pmsData.PM_AE_UG_2_5);
      // cdh.printf("PM 10.0 (ug/m3): %u\n\n", pmsData.PM_AE_UG_10_0);
    }
  }

  // Air Quality
  if (AQ_ENABLED) {
    aq_level = air_quality.slope();
    uint16_t raw = air_quality.get_raw();
    cdh.printf("Air quality: %u (%s)\r\n", raw, air_quality_to_string(aq_level));
  }

  // BME
  if (BME_ENABLED && bme_data.update(bme)) {
    cdh.printf("Temperature: %.2f [deg C]\r\n", bme_data.temp_c);
    cdh.printf("Humidity: %.2f [%%]\r\n", bme_data.hum_pct);
    cdh.printf("Pressure: %.2f [hPa]\r\n", bme_data.press_hpa);
  }

  // TODO: FIX ME
  if (GPS_ENABLED && sensor.gps_is_data_available()) {
    int data = sensor.gps_read_byte();
    if (data >= 0) {
      cdh.printf("%c", (char)data);
      // com.printf("%c", (char)data);
    }
  }
  delay(1000);
}

// ==== Setup Libs ====

void halt() {
  while (true) {
    delay(1000);
  }
}

void setup_pm25_sensor() {
  if (!PMS_ENABLED) return;
  cdh.println("Starting PM2.5 sensor...");
#if PMS_USE_SOFTWARE
  pmsSerial.begin(kPmBaud);
#else
  Serial2.setTX(kPmTxPin);
  Serial2.setRX(kPmRxPin);
  Serial2.begin(kPmBaud);
#endif

  pms.passiveMode();  // Only when we request data
}

void setup_air_quality_sensor() {
  if (!AQ_ENABLED) return;
  cdh.println("Starting Air Quality Sensor.");
  const uint8_t mcp_channel = mcp_channel_from_user(kUserChannel);
  if (kUserChannel < 1 || kUserChannel > 3) {
    cdh.println("kUserChannel must be 1, 2, or 3");
    halt();
  }
  for (uint8_t sec = 1; sec <= kWarmupSeconds; sec++) {
    cdh.printf("Warming up... %u/%u s\r\n", sec, kWarmupSeconds);
    delay(1000);
  }
  if (!air_quality.begin(kMcp3208CsPin, mcp_channel, 3.3f, true)) {
    cdh.println("Air quality sensor init failed");
    halt();
  }
  cdh.printf("Air quality sensor ready (USER%u / MCP3208 ch%u)\r\n",
             kUserChannel, mcp_channel);
}

void setup_bme280_sensor() {
  if (!BME_ENABLED) return;
  cdh.println("Starting BME280 Sensor.");
  if (!bme.begin()) {
    cdh.println("BME280 init failed");
    halt();
  }
}

// ==== Other libs ====
const char *air_quality_to_string(AirQualityMp503::QualityLevel level) {
  switch (level) {
    case AirQualityMp503::FORCE_SIGNAL:
      return "High pollution (force signal)";
    case AirQualityMp503::HIGH_POLLUTION:
      return "High pollution";
    case AirQualityMp503::LOW_POLLUTION:
      return "Low pollution";
    case AirQualityMp503::FRESH_AIR:
    default:
      return "Fresh air";
  }
}

void ledCycle() {
  if (i % 3 == 0) {
    digitalWrite(myleds[0], HIGH);
    digitalWrite(myleds[1], LOW);
    digitalWrite(myleds[2], LOW);
  } else if (i % 3 == 1) {
    digitalWrite(myleds[0], LOW);
    digitalWrite(myleds[1], HIGH);
    digitalWrite(myleds[2], LOW);
  } else {
    digitalWrite(myleds[0], LOW);
    digitalWrite(myleds[1], LOW);
    digitalWrite(myleds[2], HIGH);
  }
  i++;
}