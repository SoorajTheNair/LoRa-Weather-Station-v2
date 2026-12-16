// LoRa Weather Station - MCU side
//
// Receives the packed BME280 + light + pH + wind + rain payload transmitted by
// the remote STM32 node over an SX1262 radio (SPI), applies the BME280
// compensation formulas and forwards the physical values to the Python app
// over the Bridge.

#include <SPI.h>
#include <RadioLib.h>
#include <Arduino_RouterBridge.h>
#include <vector>

// UNO Q -> SX1262 wiring
#define NSS   10  // D10 / PB9
#define DIO1   8  // D8  / PB4
#define RST    4  // D4  / PA12
#define BUSY   2  // D2  / PB3

// Radio settings: must match the transmitter exactly.
static const float RADIO_FREQ_MHZ = 865.0;
static const float RADIO_BW_KHZ = 125.0;
static const uint8_t RADIO_SF = 9;
static const uint8_t RADIO_CR = 7;  // 4/7
static const uint8_t RADIO_SYNC_WORD = 0x12;  // private network
static const uint8_t RADIO_PREAMBLE = 8;

// Status codes sent to Python via the "lora_status" Bridge call.
static const int STATUS_INIT_FAILED = 0;
static const int STATUS_READY = 1;
static const int STATUS_BAD_LENGTH = 2;
static const int STATUS_RX_ERROR = 3;

// Payload flags bits (must match the transmitter's PKT_FLAG_* defines).
static const uint8_t PKT_FLAG_FAST_MODE   = 0x01;  // node is in 10 s mode (big change)
static const uint8_t PKT_FLAG_BME_ERROR   = 0x02;  // BME280 read failed, raw values are 0
static const uint8_t PKT_FLAG_LIGHT_ERROR = 0x04;  // BH1750 read failed
static const uint8_t PKT_FLAG_FIRST_PKT   = 0x08;  // first packet after boot

#pragma pack(push, 1)
typedef struct {
    int32_t  temp_raw;
    int32_t  press_raw;
    int32_t  hum_raw;
    uint16_t light_raw;
    int16_t  ph_x100;           // rainwater pH * 100
    uint16_t wind_speed_x100;   // average wind speed since last packet, m/s * 100
    uint32_t rain_mm_x100;      // cumulative rainfall since boot, mm * 100

    uint16_t dig_T1;
    int16_t dig_T2;
    int16_t dig_T3;
    uint16_t dig_P1;
    int16_t dig_P2;
    int16_t dig_P3;
    int16_t dig_P4;
    int16_t dig_P5;
    int16_t dig_P6;
    int16_t dig_P7;
    int16_t dig_P8;
    int16_t dig_P9;
    uint8_t dig_H1;
    int16_t dig_H2;
    uint8_t dig_H3;
    int16_t dig_H4;
    int16_t dig_H5;
    int8_t dig_H6;

    uint16_t seq;
    uint8_t  flags;
} SensorPayload;  // 58 bytes
#pragma pack(pop)

SX1262 radio = new Module(NSS, DIO1, RST, BUSY);

int32_t t_fine;

float BME280_Comp_Temp(int32_t adc_T, SensorPayload& p) {
    float var1 = ((adc_T / 16384.0 - p.dig_T1 / 1024.0) * p.dig_T2);
    float var2 = (((adc_T / 131072.0 - p.dig_T1 / 8192.0) *
                   (adc_T / 131072.0 - p.dig_T1 / 8192.0)) * p.dig_T3);

    t_fine = (int32_t)(var1 + var2);
    return (var1 + var2) / 5120.0;
}

float BME280_Comp_Press(int32_t adc_P, SensorPayload& p) {
    float var1, var2, press;

    var1 = (t_fine / 2.0) - 64000.0;
    var2 = var1 * var1 * p.dig_P6 / 32768.0;
    var2 = var2 + var1 * p.dig_P5 * 2.0;
    var2 = (var2 / 4.0) + (p.dig_P4 * 65536.0);
    var1 = (p.dig_P3 * var1 * var1 / 524288.0 + p.dig_P2 * var1) / 524288.0;
    var1 = (1.0 + var1 / 32768.0) * p.dig_P1;

    if (var1 == 0) return 0;

    press = 1048576.0 - adc_P;
    press = (press - var2 / 4096.0) * 6250.0 / var1;
    var1 = p.dig_P9 * press * press / 2147483648.0;
    var2 = press * p.dig_P8 / 32768.0;

    return press + (var1 + var2 + p.dig_P7) / 16.0;
}

float BME280_Comp_Hum(int32_t adc_H, SensorPayload& p) {
    float h = t_fine - 76800.0;

    h = (adc_H - (p.dig_H4 * 64.0 + p.dig_H5 / 16384.0 * h)) *
        (p.dig_H2 / 65536.0 * (1.0 + p.dig_H6 / 67108864.0 * h *
        (1.0 + p.dig_H3 / 67108864.0 * h)));

    h = h * (1.0 - p.dig_H1 * h / 524288.0);

    if (h > 100.0) h = 100.0;
    if (h < 0.0) h = 0.0;

    return h;
}

void setup() {
    Monitor.begin(115200);
    Bridge.begin();

    int state = radio.begin();
    if (state != RADIOLIB_ERR_NONE) {
        Monitor.print("SX1262 init failed, code: ");
        Monitor.println(state);
        while (true) {
            Bridge.notify("lora_status", STATUS_INIT_FAILED, state);
            delay(5000);
        }
    }

    radio.setFrequency(RADIO_FREQ_MHZ);
    radio.setBandwidth(RADIO_BW_KHZ);
    radio.setSpreadingFactor(RADIO_SF);
    radio.setCodingRate(RADIO_CR);
    radio.setSyncWord(RADIO_SYNC_WORD);
    radio.setPreambleLength(RADIO_PREAMBLE);
    radio.setCRC(true);
    radio.setOutputPower(22);          // match the transmitter's 22 dBm so the ACK reaches as far as the incoming signal
    radio.setCurrentLimit(140);        // allow the PA enough current for 22 dBm
    radio.setRxBoostedGainMode(true);  // ~3 dB better RX sensitivity

    Monitor.println("SX1262 receiver ready (865.0 MHz, SF9, BW125, CR4/7, sync 0x12)");
    Bridge.notify("lora_status", STATUS_READY, 0);
}

void loop() {
    uint8_t buffer[256];
    int state = radio.receive(buffer, sizeof(SensorPayload));

    if (state == RADIOLIB_ERR_NONE) {
        size_t len = radio.getPacketLength();
        if (len != sizeof(SensorPayload)) {
            Monitor.print("Unexpected packet length: ");
            Monitor.println((int)len);
            Bridge.notify("lora_status", STATUS_BAD_LENGTH, (int)len);
            return;
        }

        SensorPayload payload;
        memcpy(&payload, buffer, sizeof(SensorPayload));

        // Send the ACK before the (comparatively slow) BME280 compensation math below.
        // The 100 ms delay gives the transmitter time to switch into RX mode before the
        // ACK goes out; output power for this transmit comes from the same boosted
        // setOutputPower(22)/setCurrentLimit(140) config set in setup(), so the ACK
        // travels just as far as the sensor node's own transmission.
        delay(100);
        uint8_t ack[] = "ACK";
        int ackState = radio.transmit(ack, 3);
        if (ackState == RADIOLIB_ERR_NONE) {
            Monitor.println("ACK sent to sensor node");
        } else {
            Monitor.print("ACK send failed, code: ");
            Monitor.println(ackState);
        }

        bool bme_ok = !(payload.flags & PKT_FLAG_BME_ERROR);
        bool light_ok = !(payload.flags & PKT_FLAG_LIGHT_ERROR);

        float temp_c = 0, press_hpa = 0, hum_pct = 0;
        if (bme_ok) {
            temp_c = BME280_Comp_Temp(payload.temp_raw, payload);
            press_hpa = BME280_Comp_Press(payload.press_raw, payload) / 100.0;
            hum_pct = BME280_Comp_Hum(payload.hum_raw, payload);
        }
        float lux = light_ok ? (payload.light_raw / 1.2) : 0;

        float ph = payload.ph_x100 / 100.0;
        float wind_mps = payload.wind_speed_x100 / 100.0;
        float rain_mm = payload.rain_mm_x100 / 100.0;

        std::vector<float> values = {
            temp_c,
            press_hpa,
            hum_pct,
            lux,
            ph,
            wind_mps,
            rain_mm,
            radio.getRSSI(),
            radio.getSNR(),
            (float)payload.seq,
            (float)payload.flags,
        };
        Bridge.notify("lora_packet", values);

        Monitor.print("RX #");
        Monitor.print(payload.seq);
        Monitor.print(payload.flags & PKT_FLAG_FAST_MODE ? " [FAST] " : " [NORM] ");
        Monitor.print("T=");
        Monitor.print(temp_c);
        Monitor.print("C  P=");
        Monitor.print(press_hpa);
        Monitor.print("hPa  H=");
        Monitor.print(hum_pct);
        Monitor.print("%  pH=");
        Monitor.print(ph);
        Monitor.print("  wind=");
        Monitor.print(wind_mps);
        Monitor.print("m/s  rain=");
        Monitor.print(rain_mm);
        Monitor.print("mm  RSSI=");
        Monitor.println(radio.getRSSI());
    } else if (state != RADIOLIB_ERR_RX_TIMEOUT) {
        Monitor.print("RX error: ");
        Monitor.println(state);
        Bridge.notify("lora_status", STATUS_RX_ERROR, state);
        delay(100);
    }
}
