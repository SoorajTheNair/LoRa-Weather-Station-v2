"""LoRa Weather Station - MPU side.

The sketch receives the remote node's packet over the SX1262 radio, compensates the
BME280 readings (temperature/humidity/pressure), plus light, pH, wind speed and
cumulative rainfall, and pushes the result here over the Bridge. This side:

  * stores every reading in a SQLite table together with its timestamp
  * pushes it live to the web dashboards (weather + LoRa link quality)
  * lets you query, export and clear the database from the Database tab
"""

import logging
import os
import sqlite3
import time
from datetime import datetime, timezone

from arduino.app_utils import App, Bridge
from arduino.app_bricks.dbstorage_sqlstore import SQLStore
from arduino.app_bricks.web_ui import WebUI

DB_NAME = "weather-station.db"
TABLE = "readings"
MAX_ROWS = 20000  # rows scanned per history query
MAX_QUERY_ROWS = 1000  # rows returned by the SQL console

logger = logging.getLogger("weather-station")
logging.basicConfig(level=logging.INFO)

# The brick puts its databases under /app/data when running on the board.
DATA_DIR = "/app/data" if os.path.isdir("/app/data") else os.path.join(os.getcwd(), "data")

db = SQLStore(DB_NAME)
db.create_table(TABLE, {
    "id": "INTEGER PRIMARY KEY AUTOINCREMENT",
    "ts_ms": "INTEGER",
    "ts": "TEXT",
    "temperature": "REAL",
    "pressure": "REAL",
    "humidity": "REAL",
    "light": "REAL",
    "ph": "REAL",
    "wind_speed": "REAL",
    "rain_mm": "REAL",
    "seq": "INTEGER",
    "flags": "INTEGER",
    "rssi": "REAL",
    "snr": "REAL",
})


def _db_file():
    """Path of the SQLite file the brick opened, for direct read-only queries."""
    for attr in ("db_path", "database_path", "path", "_db_path", "_path"):
        value = getattr(db, attr, None)
        if isinstance(value, str) and value.endswith(".db") and os.path.exists(value):
            return value
    for candidate in (
        os.path.join(DATA_DIR, DB_NAME),
        os.path.join(DATA_DIR, "dbstorage_sqlstore", DB_NAME),
        os.path.join(os.getcwd(), "data", DB_NAME),
    ):
        if os.path.exists(candidate):
            return candidate
    return os.path.join(DATA_DIR, DB_NAME)


DB_FILE = _db_file()
logger.info("SQLite file for the Database tab: %s", DB_FILE)


def _migrate_columns():
    """Add columns introduced by the pH/wind/rain-gauge payload to a pre-existing db file."""
    new_columns = {
        "ph": "REAL",
        "wind_speed": "REAL",
        "rain_mm": "REAL",
        "seq": "INTEGER",
        "flags": "INTEGER",
    }
    try:
        conn = sqlite3.connect(DB_FILE, timeout=5)
        try:
            existing = {r[1] for r in conn.execute("PRAGMA table_info(%s)" % TABLE)}
            for name, col_type in new_columns.items():
                if name not in existing:
                    conn.execute("ALTER TABLE %s ADD COLUMN %s %s" % (TABLE, name, col_type))
            conn.commit()
        finally:
            conn.close()
    except sqlite3.Error as e:
        logger.warning("Column migration skipped: %s", e)


_migrate_columns()

ui = WebUI()

STATUS_TEXT = {
    0: "SX1262 init failed",
    1: "Receiver ready, waiting for packets",
    2: "Packet with unexpected length dropped",
    3: "Radio RX error",
}

# The RadioLib error codes worth explaining on the dashboard.
RADIOLIB_HINTS = {
    -2: "chip not found - the radio did not answer on SPI, check 3V3, GND, SCK/MISO/MOSI and NSS",
    -16: "SPI command timeout - check the BUSY line on D2",
    -705: "invalid frequency for this module",
}

state = {
    "latest": None,
    "packets": 0,
    "bad_packets": 0,
    "radio": "Waiting for the sketch to start...",
    "last_seen_ms": None,
}


# --- database helpers -------------------------------------------------------

def _rows(limit=MAX_ROWS):
    rows = db.read(TABLE, order_by="ts_ms DESC", limit=limit) or []
    return [dict(r) for r in rows]


def _connect(read_only=True):
    if read_only:
        return sqlite3.connect("file:%s?mode=ro" % DB_FILE, uri=True, timeout=5)
    return sqlite3.connect(DB_FILE, timeout=5)


def db_stats():
    stats = {"table": TABLE, "rows": 0, "first_ts": None, "last_ts": None, "size_bytes": 0,
             "file": DB_FILE}
    try:
        stats["size_bytes"] = os.path.getsize(DB_FILE)
    except OSError:
        pass
    try:
        conn = _connect()
        try:
            row = conn.execute(
                "SELECT COUNT(*), MIN(ts), MAX(ts) FROM %s" % TABLE).fetchone()
            stats["rows"], stats["first_ts"], stats["last_ts"] = row[0], row[1], row[2]
            stats["columns"] = [r[1] for r in conn.execute("PRAGMA table_info(%s)" % TABLE)]
        finally:
            conn.close()
    except sqlite3.Error as e:
        stats["error"] = str(e)
    return stats


def run_sql(sql):
    """Run a single read-only statement and return columns + rows."""
    statement = (sql or "").strip().rstrip(";").strip()
    if not statement:
        return {"error": "Type a query first."}
    if ";" in statement:
        return {"error": "One statement at a time, please."}
    if not statement.lower().startswith(("select", "with", "pragma", "explain")):
        return {"error": "Only SELECT / WITH / PRAGMA / EXPLAIN queries are allowed here. "
                         "Use the Clear button to delete data."}

    try:
        conn = _connect()
        try:
            cursor = conn.execute(statement)
            columns = [d[0] for d in cursor.description] if cursor.description else []
            rows = cursor.fetchmany(MAX_QUERY_ROWS + 1)
        finally:
            conn.close()
    except sqlite3.Error as e:
        return {"error": str(e)}

    truncated = len(rows) > MAX_QUERY_ROWS
    return {
        "columns": columns,
        "rows": [list(r) for r in rows[:MAX_QUERY_ROWS]],
        "truncated": truncated,
        "sql": statement,
    }


# --- web API ----------------------------------------------------------------

def on_history(minutes: str):
    """Readings from the last `minutes` minutes, oldest first. 'all' returns everything."""
    if str(minutes).lower() in ("all", "0"):
        rows = _rows()
    else:
        try:
            window_ms = max(int(minutes), 1) * 60 * 1000
        except (TypeError, ValueError):
            window_ms = 60 * 60 * 1000
        cutoff = int(time.time() * 1000) - window_ms
        rows = [r for r in _rows() if (r.get("ts_ms") or 0) >= cutoff]

    rows.reverse()
    return {"readings": rows}


def on_status():
    return {
        "radio": state["radio"],
        "packets": state["packets"],
        "bad_packets": state["bad_packets"],
        "last_seen_ms": state["last_seen_ms"],
        "latest": state["latest"],
    }


ui.expose_api("GET", "/history/{minutes}", on_history)
ui.expose_api("GET", "/status", on_status)
ui.expose_api("GET", "/db_stats", db_stats)


def _payload(args):
    """WebSocket handlers get called as (sid, data) or (data) depending on the brick."""
    data = args[-1] if args else {}
    return data if isinstance(data, dict) else {}


def on_run_sql(*args):
    data = _payload(args)
    result = run_sql(data.get("sql", ""))
    ui.send_message("sql_result", result)


def on_clear_data(*args):
    try:
        conn = _connect(read_only=False)
        try:
            conn.execute("DELETE FROM %s" % TABLE)
            conn.commit()
        finally:
            conn.close()
        state["latest"] = None
        state["packets"] = 0
        state["last_seen_ms"] = None
        logger.info("Readings table cleared from the Database tab")
        ui.send_message("db_stats", dict(db_stats(), message="All readings deleted."))
    except sqlite3.Error as e:
        logger.error("Could not clear the table: %s", e)
        ui.send_message("db_stats", dict(db_stats(), error=str(e)))


def on_get_db_stats(*args):
    ui.send_message("db_stats", db_stats())


ui.on_message("run_sql", on_run_sql)
ui.on_message("clear_data", on_clear_data)
ui.on_message("get_db_stats", on_get_db_stats)


# --- Bridge callbacks -------------------------------------------------------

def on_lora_packet(values):
    """Bridge callback: [temp_c, press_hPa, hum_%, lux, ph, wind_mps, rain_mm, rssi, snr, seq, flags]."""
    if values is None or len(values) < 11:
        logger.warning("Ignoring malformed LoRa payload: %s", values)
        state["bad_packets"] += 1
        return

    flags = int(values[10])
    now = datetime.now(timezone.utc)
    reading = {
        "ts_ms": int(now.timestamp() * 1000),
        "ts": now.isoformat(),
        "temperature": round(float(values[0]), 2),
        "pressure": round(float(values[1]), 2),
        "humidity": round(float(values[2]), 2),
        "light": round(float(values[3]), 2),
        "ph": round(float(values[4]), 2),
        "wind_speed": round(float(values[5]), 2),
        "rain_mm": round(float(values[6]), 2),
        "rssi": round(float(values[7]), 1),
        "snr": round(float(values[8]), 1),
        "seq": int(values[9]),
        "flags": flags,
    }

    db.store(TABLE, reading)

    state["latest"] = reading
    state["packets"] += 1
    state["last_seen_ms"] = reading["ts_ms"]
    state["radio"] = "Receiving packets (last RSSI %.1f dBm, SNR %.1f dB)" % (
        reading["rssi"], reading["snr"])

    ui.send_message("reading", reading)

    logger.info("#%d [%s] T=%.2f C  P=%.2f hPa  H=%.2f %%  light=%.0f lx  pH=%.2f  "
                "wind=%.2f m/s  rain=%.2f mm  RSSI=%.1f dBm  SNR=%.1f dB  stored",
                reading["seq"], "FAST" if flags & 0x01 else "NORM",
                reading["temperature"], reading["pressure"], reading["humidity"],
                reading["light"], reading["ph"], reading["wind_speed"], reading["rain_mm"],
                reading["rssi"], reading["snr"])

    ui.send_message("link", {"packets": state["packets"],
                             "radio": state["radio"]})


def on_lora_status(code, detail):
    text = STATUS_TEXT.get(code, "Unknown radio status %s" % code)
    if code == 0:
        hint = RADIOLIB_HINTS.get(detail, "check the SX1262 wiring on NSS D10, DIO1 D8, RST D4, BUSY D2")
        text = "%s (RadioLib code %s): %s" % (text, detail, hint)
    elif code == 2:
        text = "%s (got %s bytes, expected 58)" % (text, detail)
    elif code == 3:
        text = "%s (RadioLib code %s)" % (text, detail)

    if code in (2, 3):
        state["bad_packets"] += 1
    else:
        state["radio"] = text

    logger.info("Radio status: %s", text)
    ui.send_message("radio_status", {"code": code, "text": text,
                                     "bad_packets": state["bad_packets"]})


Bridge.provide("lora_packet", on_lora_packet)
Bridge.provide("lora_status", on_lora_status)

logger.info("Weather station ready.")

App.run()
