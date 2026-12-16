# LoRa Weather Station

Receives the remote weather node's LoRa packets on an SX1262 wired to the UNO Q's SPI bus,
shows them on a web dashboard and logs them to SQLite with timestamps.

## Wiring (UNO Q → SX1262)

| Signal | Pin |
| ------ | --- |
| NSS    | D10 |
| DIO1   | D8  |
| RST    | D4  |
| BUSY   | D2  |

SPI (SCK/MISO/MOSI) goes to the UNO Q's standard SPI pins.

## Radio settings

865.0 MHz · SF9 · BW 125 kHz · CR 4/7 · preamble 8 · sync word 0x12 · CRC on —
identical to the transmitter. Change them in `sketch/sketch.ino` if the node changes.

## Packet format

58 bytes, packed: the three BME280 raw readings, the BH1750 light raw count, the
rainwater pH (already converted on the node, `pH * 100`), the average wind speed since
the last packet (`m/s * 100`), the cumulative rainfall since boot (`mm * 100`), the
BME280 calibration block, and a packet sequence number + status flags byte. The sketch
applies the BME280 compensation formulas and sends the physical values to Python over
the Bridge (`lora_packet`).

**The transmitter node's `SensorPayload` struct must match this receiver's layout exactly**
(it's read with a raw `memcpy`, no field names cross the radio link):

```c
typedef struct {
    int32_t  temp_raw;
    int32_t  press_raw;
    int32_t  hum_raw;
    uint16_t light_raw;
    int16_t  ph_x100;           // rainwater pH * 100 (e.g. 652 = 6.52)
    uint16_t wind_speed_x100;   // average wind since last packet, m/s * 100
    uint32_t rain_mm_x100;      // cumulative rainfall since boot, mm * 100
    // ... BME280 calibration block, unchanged ...
    uint16_t seq;                // packet counter
    uint8_t  flags;              // PKT_FLAG_* bits (fast mode / sensor errors / first packet)
} SensorPayload;
```

The node already does the pH conversion, wind-pulse-to-speed averaging and tip-to-mm
conversion before transmitting, so the receiver only has to divide by 100 to recover the
physical units. The node also adapts its own transmit interval (30 s normally, 10 s after
a large reading change) and reports which mode it's in via `flags & 0x01`.

## Dashboards

`http://<board-ip>:7000`

* **Weather** — temperature, humidity, pressure, light, rainwater pH, wind speed and
  cumulative rainfall, live plus history charts, straight from the transmitter's packet.
* **LoRa Link** — RSSI, SNR, packet counters, the node's current TX mode/sequence number
  and radio status.
* **Database** — row counts, CSV/JSON export, and a read-only SQL console.

Hovering a chart shows a crosshair and the exact value with its timestamp. The history
window selector reads back from the database, so the charts survive a page reload.

## Database

SQLite, via the SQL storage brick: `/app/data/weather-station.db`, table `readings` —
`ts_ms`, `ts` (ISO 8601 UTC), `temperature`, `pressure`, `humidity`, `light`, `ph`,
`wind_speed`, `rain_mm`, `seq`, `flags`, `rssi`, `snr`. Columns are added automatically to
a pre-existing database file on first start after an update.

The Database tab exports the selected range as CSV or JSON (the file is built in the
browser, so it lands in your downloads folder) and runs queries against the live database.
The console accepts `SELECT`, `WITH`, `PRAGMA` and `EXPLAIN` only — it opens SQLite
read-only, so a stray `DROP` can't touch the data. Deleting is deliberate and separate:
the *Delete all readings* button, behind a confirmation.
