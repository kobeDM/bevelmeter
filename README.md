# bevelmeter
KXR94-2050+ESP32 for bevel monitoring

## Sketch
- `KXR94-2050_ESP32_influx_wifi/` : reads KXR94-2050 (ADC pins 32/33/34) every 2 s and
  writes to InfluxDB v1 (`cn1`, measurement `bevel`, tag `device`,
  fields `xg`/`yg`/`zg` [m/s^2], `xdeg`/`ydeg` [deg]).

Required libraries: ESP32 Arduino core 2.x or later, InfluxDB Client for Arduino.

## Debug mode (`DEBUG_MODE 1`)
Error and connection events (boot/reset reason, WiFi disconnect reason,
InfluxDB write failures and recoveries) are written to `/error_log.txt` on LittleFS
(rotated to `/error_log.old.txt` at 64 kB).

- HTTP: `http://<ESP32 IP>/log`, `/log/old`, `/log/pending`, `/log/clear`
- Serial (115200): `dump`, `dumpold`, `dumppending`, `clear`

The same entries are sent to InfluxDB (`cn1`, measurement `bevel_log`,
tags `device`/`level`, fields `msg`, `boot`, `uptime` [s], `rssi` [dBm], `heap` [byte]).
Entries are queued in `/log_pending.txt` (`/log/pending`) while the server is unreachable
and uploaded (20 entries per request) after the next successful data write.

```
influx -host 10.37.0.216 -username root -password root -database cn1 -precision rfc3339 \
  -execute "SELECT level,msg,rssi FROM bevel_log WHERE time > now()-1d tz('Asia/Tokyo')"
```
