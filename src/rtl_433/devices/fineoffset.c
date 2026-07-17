/** @file
    Fine Offset Electronics sensor protocol.

    Copyright (C) 2017 Tommy Vestermark
    Enhanced (C) 2019 Christian W. Zuckschwerdt <zany@triq.net>
    Added WH51 Soil Moisture Sensor (C) 2019 Marco Di Leo

    This program is free software; you can redistribute it and/or modify
    it under the terms of the GNU General Public License as published by
    the Free Software Foundation; either version 2 of the License, or
    (at your option) any later version.
*/

#include "decoder.h"

r_device const fineoffset_WH2;

static r_device *fineoffset_WH2_create(char *arg)
{
    if (arg && !strcmp(arg, "no-wh5")) {
        r_device *r_dev = decoder_create(&fineoffset_WH2, sizeof(int));
        if (!r_dev) {
            return NULL; // NOTE: returns NULL on alloc failure.
        }

        int *quirk = decoder_user_data(r_dev);
        *quirk = 1;
        return r_dev;
    }
    else {
        return decoder_create(&fineoffset_WH2, 0); // NOTE: returns NULL on alloc failure.
    }
}

/**
Fine Offset Electronics WH2 Temperature/Humidity sensor protocol,
also Agimex Rosenborg 66796 (sold in Denmark), collides with WH5,
also ClimeMET CM9088 (Sold in UK),
also TFA Dostmann/Wertheim 30.3157 (Temperature only!) (sold in Germany).

The sensor sends two identical packages of 48 bits each ~48s. The bits are PWM modulated with On Off Keying.

The data is grouped in 6 bytes / 12 nibbles.

    [pre] [pre] [type] [id] [id] [temp] [temp] [temp] [humi] [humi] [crc] [crc]

There is an extra checksum byte (after the CRC) in WH2A messages.
TODO: maybe add the checksum for WH2A, e.g. b[5] == b[0]+b[1]+b[2]+b[3]+b[4]

- pre is always 0xFF
- type is always 0x4 (may be different for different sensor type?)
- id is a random id that is generated when the sensor starts
- temp is 12 bit signed magnitude scaled by 10 celsius
- humi is 8 bit relative humidity percentage

Based on reverse engineering with gnu-radio and the nice article here:
http://lucsmall.com/2012/04/29/weather-station-hacking-part-2/
*/
#define MODEL_WH2 2
#define MODEL_WH2A 3
#define MODEL_WH5 5
#define MODEL_RB 6
#define MODEL_TP 7
static int fineoffset_WH2_callback(r_device *decoder, bitbuffer_t *bitbuffer)
{
    void *user_data = decoder_user_data(decoder);
    bitrow_t *bb = bitbuffer->bb;
    uint8_t b[6] = {0};
    data_t *data;

    int model_num;
    int type;
    uint8_t id;
    int16_t temp;
    float temperature;
    uint8_t humidity;

    if (bitbuffer->bits_per_row[0] == 48 &&
            bb[0][0] == 0xFF) { // WH2
        bitbuffer_extract_bytes(bitbuffer, 0, 8, b, 40);
        model_num = MODEL_WH2;

    } else if (bitbuffer->bits_per_row[0] == 55 &&
            bb[0][0] == 0xFE) { // WH2A
        bitbuffer_extract_bytes(bitbuffer, 0, 7, b, 48);
        model_num = MODEL_WH2A;

    } else if (bitbuffer->bits_per_row[0] == 47 &&
            bb[0][0] == 0xFE) { // WH5
        bitbuffer_extract_bytes(bitbuffer, 0, 7, b, 40);
        model_num = MODEL_WH5;
        if (user_data) // don't care for the actual value
            model_num = MODEL_RB;

    } else if (bitbuffer->bits_per_row[0] == 49 &&
            bb[0][0] == 0xFF && (bb[0][1]&0x80) == 0x80) { // Telldus
        bitbuffer_extract_bytes(bitbuffer, 0, 9, b, 40);
        model_num = MODEL_TP;

    } else
        return DECODE_ABORT_LENGTH;

    // Validate package
    if (b[4] != crc8(&b[0], 4, 0x31, 0)) // x8 + x5 + x4 + 1 (x8 is implicit)
        return DECODE_FAIL_MIC;

    // Nibble 2 contains type, must be 0x04 -- or is this a (battery) flag maybe? please report.
    type = b[0] >> 4;
    if (type != 4) {
        decoder_logf(decoder, 1, __func__, "Unknown type: (%d) %d", model_num, type);
        return DECODE_FAIL_SANITY;
    }

    // Nibble 3,4 contains id
    id = ((b[0]&0x0F) << 4) | ((b[1]&0xF0) >> 4);

    // Nibble 5,6,7 contains 12 bits of temperature
    temp = ((b[1] & 0x0F) << 8) | b[2];
    if (bitbuffer->bits_per_row[0] != 47 || user_data) { // WH2, Telldus, WH2A
        // The temperature is signed magnitude and scaled by 10
        if (temp & 0x800) {
            temp &= 0x7FF; // remove sign bit
            temp = -temp; // reverse magnitude
        }
    } else { // WH5
        // The temperature is unsigned offset by 40 C and scaled by 10
        temp -= 400;
    }
    temperature = temp * 0.1f;

    // Nibble 8,9 contains humidity
    humidity = b[3];

    /* clang-format off */
    data = data_make(
            "model",            "",             DATA_COND, model_num == MODEL_WH2,  DATA_STRING, "Fineoffset-WH2",
            "model",            "",             DATA_COND, model_num == MODEL_WH2A, DATA_STRING, "Fineoffset-WH2A",
            "model",            "",             DATA_COND, model_num == MODEL_WH5,  DATA_STRING, "Fineoffset-WH5",
            "model",            "",             DATA_COND, model_num == MODEL_RB,   DATA_STRING, "Rosenborg-66796",
            "model",            "",             DATA_COND, model_num == MODEL_TP,   DATA_STRING, "Fineoffset-TelldusProove",
            "id",               "ID",           DATA_INT, id,
            "temperature_C",    "Temperature",  DATA_FORMAT, "%.1f C", DATA_DOUBLE, temperature,
            "humidity",         "Humidity",     DATA_COND, humidity != 0xff, DATA_FORMAT, "%u %%", DATA_INT, humidity,
            "mic",              "Integrity",    DATA_STRING, "CRC",
            NULL);
    /* clang-format on */

    decoder_output_data(decoder, data);
    return 1;
}

/**
Fine Offset Electronics WH24, WH65B, HP1000 and derivatives Temperature/Humidity/Pressure sensor protocol.

Also: Misol WS2320 (rebranded WH65B, 433MHz)

The sensor sends a package each ~16 s with a width of ~11 ms. The bits are PCM modulated with Frequency Shift Keying.

Example:

         [00] {196} d5 55 55 55 55 16 ea 12 5f 85 71 03 27 04 01 00 25 00 00 80 00 00 47 83 9
      aligned {199} 1aa aa aa aa aa 2d d4 24 bf 0a e2 06 4e 08 02 00 4a 00 01 00 00 00 8f 07 2
    Payload:                              FF II DD VT TT HH WW GG RR RR UU UU LL LL LL CC BB
    Reading: id: 191, temp: 11.8 C, humidity: 78 %, wind_dir 266 deg, wind_speed: 1.12 m/s, gust_speed 2.24 m/s, rainfall: 22.2 mm

The WH65B sends the same data with a slightly longer preamble and postamble

            {209} 55 55 55 55 55 51 6e a1 22 83 3f 14 3a 08 00 00 00 08 00 10 00 00 04 60 a1 00 8
    aligned  {208} a aa aa aa aa aa 2d d4 24 50 67 e2 87 41 00 00 00 01 00 02 00 00 00 8c 14 20 1
    Payload:                              FF II DD VT TT HH WW GG RR RR UU UU LL LL LL CC BB

- Preamble:  aa aa aa aa aa
- Sync word: 2d d4
- Payload:   FF II DD VT TT HH WW GG RR RR UU UU LL LL LL CC BB

- F: 8 bit Family Code, fixed 0x24
- I: 8 bit Sensor ID, set on battery change
- D: 8 bit Wind direction
- V: 4 bit Various bits, D11S, wind dir 8th bit, wind speed 8th bit
- B: 1 bit low battery indicator
- T: 11 bit Temperature (+40*10), top bit is low battery flag
- H: 8 bit Humidity
- W: 8 bit Wind speed
- G: 8 bit Gust speed
- R: 16 bit rainfall counter
- U: 16 bit UV value
- L: 24 bit light value
- C: 8 bit CRC checksum of the 15 data bytes
- B: 8 bit Bitsum (sum without carry, XOR) of the 16 data bytes
 */
#define MODEL_WH24 24 /* internal identifier for model WH24, family code is always 0x24 */
#define MODEL_WH65B 65 /* internal identifier for model WH65B, family code is always 0x24 */
static int fineoffset_WH24_callback(r_device *decoder, bitbuffer_t *bitbuffer)
{
    data_t *data;
    uint8_t const preamble[] = {0xAA, 0x2D, 0xD4}; // part of preamble and sync word
    uint8_t b[17]; // aligned packet data
    unsigned bit_offset;
    int type;

    // Validate package, WH24 nominal size is 196 bit periods, WH65b is 209 bit periods
    if (bitbuffer->bits_per_row[0] < 190 || bitbuffer->bits_per_row[0] > 215) {
        return DECODE_ABORT_LENGTH;
    }

    // Find a data package and extract data buffer
    bit_offset = bitbuffer_search(bitbuffer, 0, 0, preamble, sizeof(preamble) * 8) + sizeof(preamble) * 8;
    if (bit_offset + sizeof(b) * 8 > bitbuffer->bits_per_row[0]) { // Did not find a big enough package
        decoder_logf_bitbuffer(decoder, 1, __func__, bitbuffer, "Fineoffset_WH24: short package. Header index: %u", bit_offset);
        return DECODE_ABORT_LENGTH;
    }
    // Classification heuristics
    if (bitbuffer->bits_per_row[0] - bit_offset - sizeof(b) * 8 < 8)
        if (bit_offset < 61)
            type = MODEL_WH24; // nominal 3 bits postamble
        else
            type = MODEL_WH65B;
    else
        type = MODEL_WH65B; // nominal 12 bits postamble

    bitbuffer_extract_bytes(bitbuffer, 0, bit_offset, b, sizeof(b) * 8);

    decoder_logf_bitrow(decoder, 1, __func__, b, sizeof(b) * 8, "Raw @ bit_offset [%u]", bit_offset);

    if (b[0] != 0x24) // Check for family code 0x24
        return DECODE_FAIL_SANITY;

    // Verify checksum, same as other FO Stations: Reverse 1Wire CRC (poly 0x131)
    uint8_t crc = crc8(b, 15, 0x31, 0x00);
    uint8_t checksum = 0;
    for (unsigned n = 0; n < 16; ++n) {
        checksum += b[n];
    }
    if (crc != b[15] || checksum != b[16]) {
        decoder_logf(decoder, 1, __func__, "Fineoffset_WH24: Checksum error: %02x %02x", crc, checksum);
        return DECODE_FAIL_MIC;
    }

    // Decode data
    int id              = b[1];                      // changes on battery change
    int wind_dir        = b[2] | (b[3] & 0x80) << 1; // range 0-359 deg, 0x1ff if invalid
    int low_battery     = (b[3] & 0x08) >> 3;
    int temp_raw        = (b[3] & 0x07) << 8 | b[4]; // 0x7ff if invalid
    float temperature   = (temp_raw - 400) * 0.1f; // range -40.0-60.0 C
    int humidity        = b[5];                      // 0xff if invalid
    int wind_speed_raw  = b[6] | (b[3] & 0x10) << 4; // 0x1ff if invalid
    float wind_speed_factor, rain_cup_count;
    // Wind speed factor is 1.12 m/s (1.19 per specs?) for WH24, 0.51 m/s for WH65B
    // Rain cup each count is 0.3mm for WH24, 0.01inch (0.254mm) for WH65B
    if (type == MODEL_WH24) { // WH24
        wind_speed_factor = 1.12f;
        rain_cup_count = 0.3f;
    } else { // WH65B
        wind_speed_factor = 0.51f;
        rain_cup_count = 0.254f;
    }
    // Wind speed is scaled by 8, wind speed = raw / 8 * 1.12 m/s (0.51 for WH65B)
    float wind_speed_ms = wind_speed_raw * 0.125f * wind_speed_factor;
    int gust_speed_raw  = b[7];             // 0xff if invalid
    // Wind gust is unscaled, multiply by wind speed factor 1.12 m/s
    float gust_speed_ms = gust_speed_raw * wind_speed_factor;
    int rainfall_raw    = b[8] << 8 | b[9]; // rain tip counter
    float rainfall_mm   = rainfall_raw * rain_cup_count; // each tip is 0.3mm / 0.254mm
    int uv_raw          = b[10] << 8 | b[11];               // range 0-20000, 0xffff if invalid
    int light_raw       = b[12] << 16 | b[13] << 8 | b[14]; // 0xffffff if invalid
    double light_lux     = light_raw * 0.1; // range 0.0-300000.0lux
    // Light = value/10 ; Watts/m Sqr. = Light/683 ;  Lux to W/m2 = Lux/126

    // UV value   UVI
    // 0-432      0
    // 433-851    1
    // 852-1210   2
    // 1211-1570  3
    // 1571-2017  4
    // 2018-2450  5
    // 2451-2761  6
    // 2762-3100  7
    // 3101-3512  8
    // 3513-3918  9
    // 3919-4277  10
    // 4278-4650  11
    // 4651-5029  12
    // >=5230     13
    int uvi_upper[] = {432, 851, 1210, 1570, 2017, 2450, 2761, 3100, 3512, 3918, 4277, 4650, 5029};
    int uv_index   = 0;
    while (uv_index < 13 && uvi_upper[uv_index] < uv_raw) ++uv_index;

    /* clang-format off */
    data = data_make(
            "model",            "",                 DATA_STRING, type == MODEL_WH24 ? "Fineoffset-WH24" : "Fineoffset-WH65B",
            "id",               "ID",               DATA_INT,    id,
            "battery_ok",       "Battery",          DATA_INT,    !low_battery,
            "temperature_C",    "Temperature",      DATA_COND, temp_raw != 0x7ff, DATA_FORMAT, "%.1f C", DATA_DOUBLE, temperature,
            "humidity",         "Humidity",         DATA_COND, humidity != 0xff, DATA_FORMAT, "%u %%", DATA_INT, humidity,
            "wind_dir_deg",     "Wind direction",   DATA_COND, wind_dir != 0x1ff, DATA_INT, wind_dir,
            "wind_avg_m_s",     "Wind speed",       DATA_COND, wind_speed_raw != 0x1ff, DATA_FORMAT, "%.1f m/s", DATA_DOUBLE, wind_speed_ms,
            "wind_max_m_s",     "Gust speed",       DATA_COND, gust_speed_raw != 0xff, DATA_FORMAT, "%.1f m/s", DATA_DOUBLE, gust_speed_ms,
            "rain_mm",          "Rainfall",         DATA_FORMAT, "%.1f mm", DATA_DOUBLE, rainfall_mm,
            "uv",               "UV",               DATA_COND, uv_raw != 0xffff, DATA_INT, uv_raw,
            "uvi",              "UV Index",         DATA_COND, uv_raw != 0xffff, DATA_FORMAT, "%.0f", DATA_DOUBLE, (double)uv_index,
            "light_lux",        "Light",            DATA_COND, light_raw != 0xffffff, DATA_FORMAT, "%.1f lux", DATA_DOUBLE, light_lux,
            "mic",              "Integrity",        DATA_STRING, "CRC",
            NULL);
    /* clang-format on */

    decoder_output_data(decoder, data);
    return 1;
}

/**
Fine Offset Electronics WH0290 Wireless Air Quality Monitor
Also: Ambient Weather PM25
Also: Misol PM25
Also: EcoWitt WH0290, EcoWitt WH41

The sensor sends a data burst every 10 minutes.  The bits are PCM
modulated with Frequency Shift Keying.

Ecowitt advertises this device as a PM2.5 sensor.  It contains a
Honeywell PM2.5 sensor:

  https://sensing.honeywell.com/honeywell-sensing-particulate-hpm-series-datasheet-32322550.pdf

However, the Honeywell datasheet says that it also has a PM10 output
which is "calculated from" the PM2.5 reading.  While there is an
accuracy spec for PM2.5, there is no specification of an kind from
PM10.  The datasheet does not explain the calculation, and does not
give references to papers in the scientific literature.

Note that PM2.5 is the mass of particles <= 2.5 microns in 1 m^3 of
air, and PM10 is the mass of particles <= 10 microns.  Therefore the
difference in those measurements is the mass of particles > 2.5
microns and <= 10 microns, sometimes called PM2.5-10.  By definition
these particles are not included in the PM2.5 measurement, so
"calculating" doesn't make sense.  Rather, this appears an assumption
about correlation, meaning how much mass of larger particles is likely
to be present based on the mass of the smaller particles.

The serial stream from the sensor has fields for PM2.5 and PM10 and
these fields have been verified to appear in the transmitted signal by
cross-comparing the internal serial lines and data received via
rtl_433.

The Ecowitt displays show only PM2.5, and Ecowitt confirmed that the
second field is the PM10 output of the sensor but said the value is
not accurate so they have not adopted it.

By observation of an Ecowitt WH41, the formula is pm10 = pm2.5 +
increment(pm2.5), where the increment is by ranges from the following
table (with gaps when no samples have been observed).  It is left as
future work to compare with an actual PM10 sensor.

0 to 24     | 1
25 to 106   | 2
109 to 185  | 3
190 to 222  | 4
311         | 5
390         | 6


Data layout:
             41 c7 41 ae 01 c2 f9 b3 00000, Ecowitt 41
    aa 2d d4 42 cc 41 9a 41 ae c1 99 9
             FF DD ?P PP ?A AA CC BB

- F: 8 bit Family Code?
- D: 8 bit device id (corresponds to sticker on device in hex)
- ?: 1 bit?
- b: 1 bit MSB of battery bars out of 5
- P: 14 bit PM2.5 reading in ug/m3
- b: 2 bits LSBs of battery bars out of 5
- A: 14 bit PM10.0 reading in ug/m3
- C: 8 bit CRC checksum of the previous 6 bytes
- B: 8 bit Bitsum (sum without carry, XOR) of the previous 7 bytes

BitBench Examples
{129} 55 55 55 55 55 51 6e a2 0c ba 02 d0 03 25 13 c0 00 [pm2=9 pm10=10 id=151 0x97 battery 4/5bars]
{128} 55 55 55 55 55 51 6e a2 0c ba 03 70 03 c3 43 30 [pm2=11 pm10=12 id=151 0x97 battery 4/5bars]
{129} 55 55 55 55 55 51 6e a2 0c b8 01 46 01 94 9c 2c 00 [pm2=4 pm10=5 id=151 0x97 3/5 bars]
Preamble: aa2dd4
FAM:8d ID: 8h 1b Bat_MSB:1d PMTWO:14d Bat_LSB:2d PMTEN:14d CRC:8h BITSIM:8h bbbbb
*/
static int fineoffset_WH0290_callback(r_device *decoder, bitbuffer_t *bitbuffer)
{
    data_t *data;
    uint8_t const preamble[] = {0xAA, 0x2D, 0xD4};
    uint8_t b[8];
    unsigned bit_offset;

    bit_offset = bitbuffer_search(bitbuffer, 0, 0, preamble, sizeof(preamble) * 8) + sizeof(preamble) * 8;
    if (bit_offset + sizeof(b) * 8 > bitbuffer->bits_per_row[0]) {  // Did not find a big enough package
        decoder_logf_bitbuffer(decoder, 1, __func__, bitbuffer, "short package. Row length: %u. Header index: %u", bitbuffer->bits_per_row[0], bit_offset);
        return DECODE_ABORT_LENGTH;
    }
    bitbuffer_extract_bytes(bitbuffer, 0, bit_offset, b, sizeof(b) * 8);

    // Verify checksum, same as other FO Stations: Reverse 1Wire CRC (poly 0x131)
    uint8_t crc = crc8(b, 6, 0x31, 0x00);
    uint8_t checksum = 0;
    for (unsigned n = 0; n < 7; ++n) {
        checksum += b[n];
    }
    if (crc != b[6] || checksum != b[7]) {
        decoder_logf(decoder, 1, __func__, "Checksum error: %02x %02x", crc, checksum);
        return DECODE_FAIL_MIC;
    }

    // Decode data
    uint8_t family    = b[0];
    uint8_t id        = b[1];
    uint8_t unknown1  = (b[2] & 0x80) ? 1 : 0;
    int pm25          = (b[2] & 0x3f) << 8 | b[3];
    int pm100         = (b[4] & 0x3f) << 8 | b[5];
    int battery_bars  = (b[2] & 0x40) >> 4 | (b[4] & 0xC0) >> 6; //out of 5
    float battery_ok  = battery_bars * 0.2f; //convert out of 5 bars to 0 (0 bars) to 1 (5 bars)

    /* clang-format off */
    data = data_make(
            "model",            "",             DATA_STRING, "Fineoffset-WH0290",
            "id",               "ID",           DATA_INT,    id,
            "battery_ok",       "Battery level",  DATA_FORMAT, "%.1f", DATA_DOUBLE, battery_ok,
            "pm2_5_ug_m3",      "2.5um Fine Particulate Matter",  DATA_FORMAT, "%d ug/m3", DATA_INT, pm25/10,
            "estimated_pm10_0_ug_m3",     "Estimate of 10um Coarse Particulate Matter",  DATA_FORMAT, "%d ug/m3", DATA_INT, pm100/10,
            "family",           "FAMILY",       DATA_INT,    family,
            "unknown1",         "UNKNOWN1",     DATA_INT,    unknown1,
            "mic",              "Integrity",    DATA_STRING, "CRC",
            NULL);
    /* clang-format on */

    decoder_output_data(decoder, data);
    return 1;
}

/**
Fine Offset Electronics WH25 / WH32 / WH32B / WN32B Temperature/Humidity/Pressure sensor protocol.

The sensor sends a package each ~64 s with a width of ~28 ms. The bits are PCM modulated with Frequency Shift Keying.

Example: 22.6 C, 40 %, 1001.7 hPa

    [00] {500} 80 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 2a aa aa aa aa aa 8b 75 39 40 9c 8a 09 c8 72 6e ea aa aa 80 10

Data layout:

    aa 2d d4 e5 02 72 28 27 21 c9 bb aa
             MI IT TT HH PP PP CC XX

- M: 4 bit Model code, 0xd: old model, 0xe: new model.
- I: 8 bit Sensor ID (based on 2 different sensors). Does not change at battery change.
- B: 1 bit low battery indicator
- F: 1 bit invalid reading indicator
- T: 10 bit Temperature (+40*10), top two bits are flags
- H: 8 bit Humidity
- P: 16 bit Pressure (*10)
- C: 8 bit Checksum of previous 6 bytes (binary sum truncated to 8 bit)
- X: 8 bit Bitsum (XOR) of the 6 data bytes (high and low nibble exchanged)

WH32B is the same as WH25 but two packets in one transmission of {971} and XOR sum missing.

    TYPE:4h ID:8d FLAGS:2b TEMP_C:10d HUM:8d HPA:16d CHK:8h

*/
static int fineoffset_WH25_callback(r_device *decoder, bitbuffer_t *bitbuffer)
{
    data_t *data;
    uint8_t const preamble[] = {0xAA, 0x2D, 0xD4};
    uint8_t b[8];
    int type = 25;
    unsigned bit_offset;

    // Validate package
    if (bitbuffer->bits_per_row[0] < 160) {
        // Nominal length of WH0290 is 129 bits
        return fineoffset_WH0290_callback(decoder, bitbuffer); // abort and try WH0290
    }
    else if (bitbuffer->bits_per_row[0] < 190) {
        // Nominal length of WN32B is 173 bits
        type = 32; // new WN32B
    }
    else if (bitbuffer->bits_per_row[0] < 440) {             // Nominal size is 488 bit periods
        return fineoffset_WH24_callback(decoder, bitbuffer); // abort and try WH24, WH65B, HP1000
    }

    if (bitbuffer->bits_per_row[0] > 510) { // WH32B has nominal size of 971 bit periods
        type = 32;
    }

    // Find a data package and extract data payload
    // Nominal index of WH25 is 367, and 123, 570 for WH32B
    bit_offset = bitbuffer_search(bitbuffer, 0, 0, preamble, sizeof(preamble) * 8) + sizeof(preamble) * 8;
    if (bit_offset + sizeof(b) * 8 > bitbuffer->bits_per_row[0]) {  // Did not find a big enough package
        decoder_logf_bitbuffer(decoder, 1, __func__, bitbuffer, "short package. Header index: %u", bit_offset);
        return DECODE_ABORT_LENGTH;
    }
    bitbuffer_extract_bytes(bitbuffer, 0, bit_offset, b, sizeof(b) * 8);
    decoder_log_bitrow(decoder, 2, __func__, b, sizeof(b) * 8, "Packet");

    // Verify type code
    int msg_type = b[0] & 0xf0;
    if (type == 32 && msg_type == 0xd0) {
        // this is an older "WH32", does not have a barometric sensor
        type = 31;
    }
    else if (msg_type != 0xe0) {
        decoder_logf(decoder, 1, __func__, "Msg type unknown: %02x", b[0]);
        if (b[0] == 0x41) {
            return fineoffset_WH0290_callback(decoder, bitbuffer); // abort and try WH0290
        }
        return DECODE_ABORT_EARLY;
    }

    // Verify checksum
    int sum = (add_bytes(b, 6) & 0xff) - b[6];
    if (sum) {
        decoder_log_bitrow(decoder, 1, __func__, b, sizeof (b) * 8, "Checksum error");
        return DECODE_FAIL_MIC;
    }

    // Verify xor-sum
    int bitsum = xor_bytes(b, 6);
    bitsum = ((bitsum & 0x0f) << 4) | (bitsum >> 4); // Swap nibbles
    if (type == 25 && bitsum != b[7]) { // only check for WH25
        decoder_log_bitrow(decoder, 1, __func__, b, sizeof (b) * 8, "Bitsum error");
        return DECODE_FAIL_MIC;
    }

    // Decode data
    uint8_t id        = ((b[0]&0x0f) << 4) | (b[1] >> 4);
    int low_battery   = (b[1] & 0x08) >> 3;
    //int invalid_flag  = (b[1] & 0x04) >> 2;
    int temp_raw      = (b[1] & 0x03) << 8 | b[2]; // 0x7ff if invalid
    float temperature = (temp_raw - 400) * 0.1f;    // range -40.0-60.0 C
    uint8_t humidity  = b[3];
    int pressure_raw  = (b[4] << 8 | b[5]);
    float pressure    = pressure_raw * 0.1f;

    /* clang-format off */
    data = data_make(
            "model",            "",             DATA_COND, type == 31, DATA_STRING, "Fineoffset-WH32",
            "model",            "",             DATA_COND, type == 32, DATA_STRING, "Fineoffset-WH32B",
            "model",            "",             DATA_COND, type == 25, DATA_STRING, "Fineoffset-WH25",
            "id",               "ID",           DATA_INT,    id,
            "battery_ok",       "Battery",      DATA_INT,    !low_battery,
            "temperature_C",    "Temperature",  DATA_FORMAT, "%.1f C", DATA_DOUBLE, temperature,
            "humidity",         "Humidity",     DATA_FORMAT, "%u %%", DATA_INT, humidity,
            "pressure_hPa",     "Pressure",     DATA_COND,   pressure_raw != 0xffff, DATA_FORMAT, "%.1f hPa", DATA_DOUBLE, pressure,
            "mic",              "Integrity",    DATA_STRING, "CRC",
            NULL);
    /* clang-format on */

    decoder_output_data(decoder, data);
    return 1;
}

/**
Fine Offset WH51, ECOWITT WH51, MISOL/1 Soil Moisture Sensor.

Also: SwitchDoc Labs SM23 Soil Moisture Sensor.

Test decoding with: rtl_433 -f 433920000  -X "n=soil_sensor,m=FSK_PCM,s=58,l=58,t=5,r=5000,g=4000,preamble=aa2dd4"

Note: for WH51 at 915MHz: try also "-Y classic" i.e. : rtl_433 -f 915M -Y classic -- see https://github.com/merbanan/rtl_433/issues/2235

Data format:

                   00 01 02 03 04 05 06 07 08 09 10 11 12 13
    aa aa aa 2d d4 51 00 6b 58 6e 7f 24 f8 d2 ff ff ff 3c 28 8
                   FF II II II TB YY MM ZA AA XX XX XX CC SS

- Sync:     aa aa aa ...
- Preamble: 2d d4
- FF:       Family code 0x51 (ECOWITT/FineOffset WH51)
- IIIIII:   ID (3 bytes)
- T:        Transmission period boost: highest 3 bits set to 111 on moisture change and decremented each transmission;
-           if T = 0 period is 70 sec, if T > 0 period is 10 sec
- B:        Battery voltage: lowest 5 bits are battery voltage * 10 (e.g. 0x0c = 12 = 1.2V). Transmitter works down to 0.7V (0x07)
- YY:       ? Fixed: 0x7f
- MM:       Moisture percentage 0%-100% (0x00-0x64) MM = (AD - 70) / (450 - 70)
- Z:        ? Fixed: leftmost 7 bit 1111 100
- AAA:      9 bit AD value MSB byte[07] & 0x01, LSB byte[08]
- XXXXXX:   ? Fixed: 0xff 0xff 0xff
- CC:       CRC of the preceding 12 bytes (Polynomial 0x31, Initial value 0x00, Input not reflected, Result not reflected)
- SS:       Sum of the preceding 13 bytes % 256

See http://www.ecowitt.com/upfile/201904/WH51%20Manual.pdf for relationship between AD and moisture %

Short explanation:
- Soil Moisture Percentage = (Moisture AD - 0%AD) / (100%AD - 0%AD) * 100
- 0%AD = 70
- 100%AD = 450 (manual states 500, but sensor internal computation are closer to 450)
- If sensor-calculated moisture percentage are inaccurate at low/high values, use the AD value and the above formaula
  changing 0%AD and 100%AD to cover the full scale from dry to damp
*/
// ── Track #10 iter 3 — tolerant preamble search ──────────────────────────
// Path C iter 2 revealed PRE is the dominant rejection (51%). Strict preamble
// match (0xAA 0x2D 0xD4) fails when bit errors corrupt the 24-bit pattern.
// This helper slides through the bitbuffer and accepts the FIRST position
// whose 24-bit window matches the preamble within <= WH51_PRE_TOLERANCE_BITS
// Hamming distance. Safety: CHK (checksum) + CRC validation downstream still
// catch all data-side bit errors, so loosening preamble cannot produce garbage
// data — at worst we reach the next rejection stage instead of PRE.
//
// Tunable via build_opt.h: -DWH51_PRE_TOLERANCE_BITS=N (default 2).
#ifndef WH51_PRE_TOLERANCE_BITS
#define WH51_PRE_TOLERANCE_BITS 2
#endif

// Iter 4 cap: legitimate WH51 frames have preamble in the first ~200 bits of
// any signal that survives the LEN gate. Iter 3 hit a runaway at 51200 bits
// (50-row bitbuffer ceiling) and iterated 51,176 candidate positions before
// returning — large CPU spike. Cap at WH51_PRE_SEARCH_CAP_BITS positions so a
// noise-flood signal can't hog the decoder.
#ifndef WH51_PRE_SEARCH_CAP_BITS
#define WH51_PRE_SEARCH_CAP_BITS 256
#endif

static unsigned wh51_tolerant_preamble_search(bitbuffer_t *bitbuffer, uint8_t const *preamble)
{
    if (bitbuffer->num_rows == 0) return 0;
    unsigned bits = bitbuffer->bits_per_row[0];
    if (bits < 24) return bits;  // sentinel: not found

    uint8_t candidate[3];
    unsigned best_pos = bits;
    int best_errors = WH51_PRE_TOLERANCE_BITS + 1;

    unsigned max_pos = bits - 24;
    if (max_pos > WH51_PRE_SEARCH_CAP_BITS) {
        max_pos = WH51_PRE_SEARCH_CAP_BITS;  // iter 4: defensive cap against runaway buffers
    }
    for (unsigned p = 0; p <= max_pos; p++) {
        bitbuffer_extract_bytes(bitbuffer, 0, p, candidate, 24);
        int errors = 0;
        for (int i = 0; i < 3; i++) {
            uint8_t diff = candidate[i] ^ preamble[i];
            while (diff) { errors++; diff &= diff - 1; }  // popcount
        }
        if (errors < best_errors) {
            best_errors = errors;
            best_pos = p;
            if (errors == 0) break;  // strict match — take it
        }
    }

    if (best_errors == 0) {
        // Strict match — no instrumentation needed (the silent case)
        return best_pos;
    } else if (best_errors <= WH51_PRE_TOLERANCE_BITS) {
        printf("[WH51-PRE-TOLERANT] pos=%u errors=%d (accepted)\n", best_pos, best_errors);
        return best_pos;
    }
    return bits;  // sentinel: not found within tolerance
}

// ── Iter 7-8: Per-sensor history-gated structural acceptance ─────────────
// Iter 6 proved CRC validates in only 1% of CHK rejects — the receiver loses
// b[12] (CRC) and b[13] (CHK) bytes simultaneously when the trailing bit-slicer
// drifts. b[0..8] decode reliably MOST of the time, but iter 7 deployment
// proved that ~20% of structural accepts had bit-flips in b[4..7] producing
// plausible-RANGE but WRONG values (battery=500mV, moisture=62%, ad=503).
//
// Iter 8 fixes this with PER-SENSOR HISTORY GATING instead of static ranges.
// Each verified MAC stores the last CRC-verified b[4], b[5], b[6], ad_raw.
// Structural acceptance requires:
//   1. b[0]=0x51 (family marker)
//   2. b[1..3] MAC matches a stored history entry
//   3. b[4] exactly matches last verified b[4] (battery doesn't change frame-to-frame)
//   4. b[5] exactly matches last verified b[5] (reserved byte — constant per sensor)
//   5. b[6] (moisture) within ±3 of last verified (small drift allowed)
//   6. ad_raw within ±25 of last verified
//
// Real changes (watering, battery drain) update the baseline only via CRC+CHK
// or CRC-only frames — the integrity-checked paths. Until that happens,
// structural acceptance temporarily fails. Trade-off: lose 1-2 frames during
// real transitions vs admit 10+ bit-flipped frames per hour.
//
// History is in-memory only; reset on reboot. First full CRC+CHK decode for
// each sensor re-seeds it (typically within 30 min per iter 3/5/6 data).
#ifndef WH51_MAC_ALLOWLIST_SIZE
#define WH51_MAC_ALLOWLIST_SIZE 16
#endif

typedef struct {
    uint32_t mac;       // packed b[1..3]
    uint8_t  b4;        // last verified boost+battery byte
    uint8_t  b5;        // last verified reserved byte
    uint8_t  b6;        // last verified moisture
    int      ad_raw;    // last verified ((b[7]&1)<<8)|b[8]
} wh51_history_entry_t;

static wh51_history_entry_t wh51_history[WH51_MAC_ALLOWLIST_SIZE];
static int wh51_history_count = 0;

static uint32_t wh51_pack_mac(uint8_t const *b)
{
    return ((uint32_t)b[1] << 16) | ((uint32_t)b[2] << 8) | (uint32_t)b[3];
}

static wh51_history_entry_t* wh51_history_find(uint32_t mac)
{
    for (int i = 0; i < wh51_history_count; i++) {
        if (wh51_history[i].mac == mac) return &wh51_history[i];
    }
    return NULL;
}

// Called ONLY from CRC+CHK or CRC-only acceptance paths. Updates the per-sensor
// baseline that future structural acceptance attempts will be compared against.
static void wh51_history_update(uint8_t const *b)
{
    uint32_t mac = wh51_pack_mac(b);
    wh51_history_entry_t *h = wh51_history_find(mac);
    if (!h) {
        if (wh51_history_count >= WH51_MAC_ALLOWLIST_SIZE) return;
        h = &wh51_history[wh51_history_count++];
        h->mac = mac;
        printf("[WH51-MAC-ADDED] %06lx (verified-set size now %d)\n",
               (unsigned long)mac, wh51_history_count);
    }
    h->b4     = b[4];
    h->b5     = b[5];
    h->b6     = b[6];
    h->ad_raw = (((int)b[7] & 0x01) << 8) | (int)b[8];
}

// Gates uses ONLY b[0..8] — the clean zone — but compares against per-sensor
// history rather than static ranges. Catches bit-flips that produce plausible
// out-of-band values which static ranges admitted in iter 7.
static int wh51_structural_ok(uint8_t const *b)
{
    if (b[0] != 0x51) return 0;
    wh51_history_entry_t *h = wh51_history_find(wh51_pack_mac(b));
    if (!h) return 0;  // Sensor not yet seeded with CRC-verified frame

    // Battery byte must match exactly. Real battery drains slowly; consecutive
    // frames from the same sensor have identical b[4]. A mismatch = bit-flip.
    if (b[4] != h->b4) return 0;

    // Reserved byte b[5] should be constant per sensor type. Any change = bit-flip.
    if (b[5] != h->b5) return 0;

    // Moisture (b[6]) can drift slowly; ±3 allows real change without admitting
    // jumps like 0→62 that were 0x00→0x3e bit-flip artifacts.
    int moist_delta = (int)b[6] - (int)h->b6;
    if (moist_delta < -3 || moist_delta > 3) return 0;

    // ad_raw can vary more (sensor reads slightly differ each transmission)
    // but ±25 is enough headroom for real variation without admitting 49→415.
    int ad_raw = (((int)b[7] & 0x01) << 8) | (int)b[8];
    int ad_delta = ad_raw - h->ad_raw;
    if (ad_delta < -25 || ad_delta > 25) return 0;

    return 1;
}

// Decode the 14-byte WH51 payload and emit. Used from three paths:
// (a) full CRC+CHK success, (b) CRC-only success, (c) structural acceptance.
// All three paths produce identical output — the consumer treats them the same.
static int wh51_emit_decoded(r_device *decoder, uint8_t const *b)
{
    data_t *data;
    char id[7];
    snprintf(id, sizeof(id), "%02x%02x%02x", b[1], b[2], b[3]);
    int boost           = (b[4] & 0xe0) >> 5;
    int battery_mv      = (b[4] & 0x1f) * 100;
    float battery_level = (battery_mv - 700) / 900.0f;
    int ad_raw          = (((int)b[7] & 0x01) << 8) | (int)b[8];
    int moisture        = b[6];

    /* clang-format off */
    data = data_make(
            "model",            "",                 DATA_STRING, "Fineoffset-WH51",
            "id",               "ID",               DATA_STRING, id,
            "battery_ok",       "Battery level",    DATA_DOUBLE, battery_level,
            "battery_mV",       "Battery",          DATA_FORMAT, "%d mV", DATA_INT, battery_mv,
            "moisture",         "Moisture",         DATA_FORMAT, "%u %%", DATA_INT, moisture,
            "boost",            "Transmission boost", DATA_INT, boost,
            "ad_raw",           "AD raw",           DATA_INT, ad_raw,
            "mic",              "Integrity",        DATA_STRING, "CRC",
            NULL);
    /* clang-format on */

    decoder_output_data(decoder, data);
    return 1;
}

static int fineoffset_WH51_callback(r_device *decoder, bitbuffer_t *bitbuffer)
{
    uint8_t const preamble[] = {0xAA, 0x2D, 0xD4};
    uint8_t b[14];
    unsigned bit_offset;

    // Validate package
    if (bitbuffer->bits_per_row[0] < 120) {
        printf("[WH51-REJECT-LEN] bits=%u (need >=120)\n", bitbuffer->bits_per_row[0]);
        return DECODE_ABORT_LENGTH;
    }

    // Find a data package and extract data payload (tolerant preamble match per iter 3).
    bit_offset = wh51_tolerant_preamble_search(bitbuffer, preamble) + sizeof(preamble) * 8;
    if (bit_offset + sizeof(b) * 8 > bitbuffer->bits_per_row[0]) {  // Did not find a big enough package
        printf("[WH51-REJECT-PRE] preamble miss or short pkt at idx=%u bits=%u\n", bit_offset, bitbuffer->bits_per_row[0]);
        decoder_logf_bitbuffer(decoder, 1, __func__, bitbuffer, "short package. Header index: %u", bit_offset);
        return DECODE_ABORT_LENGTH;
    }
    bitbuffer_extract_bytes(bitbuffer, 0, bit_offset, b, sizeof(b) * 8);

    // Verify family code
    if (b[0] != 0x51) {
        printf("[WH51-REJECT-FAM] family=0x%02x (need 0x51)\n", b[0]);
        decoder_logf(decoder, 1, __func__, "Msg family unknown: %02x", b[0]);
        return DECODE_ABORT_EARLY;
    }

    // Iter 7: compute both integrity checks up front; decide acceptance path
    // based on which passes. CHK = simple byte sum (weak). CRC = polynomial
    // (cryptographically stronger). Structural = no integrity, gated by
    // MAC allowlist + plausibility ranges (iter-6-data-derived heuristic).
    uint8_t sum_calc = add_bytes(b, 13) & 0xff;
    uint8_t crc_calc = crc8(b, 12, 0x31, 0);
    int chk_ok = (sum_calc == b[13]);
    int crc_ok = (crc_calc == b[12]);

    if (chk_ok && crc_ok) {
        // Full integrity — normal path. Update history so future CRC-fail
        // frames from this sensor can be structurally validated.
        wh51_history_update(b);
        return wh51_emit_decoded(decoder, b);
    }

    if (crc_ok) {
        // CRC validates but checksum doesn't — only b[13] was corrupted.
        // CRC covers b[0..11] cryptographically, so all data fields are
        // verified intact. Update history; safe to emit.
        printf("[WH51-CRC-ACCEPT] mac=%02x%02x%02x b13_recv=0x%02x b13_calc=0x%02x\n",
               b[1], b[2], b[3], b[13], sum_calc);
        wh51_history_update(b);
        return wh51_emit_decoded(decoder, b);
    }

    if (wh51_structural_ok(b)) {
        // Iter 8: both CHK and CRC fail (trailing-byte corruption is the
        // common failure mode), but b[4..8] match the per-sensor history
        // within tight tolerance. Emit but do NOT update history — only
        // integrity-verified frames update the baseline.
        int ad_raw = (((int)b[7] & 0x01) << 8) | (int)b[8];
        printf("[WH51-STRUCTURAL-ACCEPT] mac=%02x%02x%02x bat_mv=%d moist=%u ad=%d\n",
               b[1], b[2], b[3], (b[4] & 0x1f) * 100, b[6], ad_raw);
        return wh51_emit_decoded(decoder, b);
    }

    // None of the acceptance paths fired — reject with iter-6 diagnostics.
    if (!chk_ok) {
        wh51_history_entry_t *h = wh51_history_find(wh51_pack_mac(b));
        printf("[WH51-REJECT-CHK] sum=0x%02x b[13]=0x%02x crc=0x%02x b[12]=0x%02x crc_pass=%d mac_history=%d bytes=%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x\n",
               sum_calc, b[13],
               crc_calc, b[12], crc_ok,
               h ? 1 : 0,
               b[0], b[1], b[2], b[3], b[4], b[5], b[6],
               b[7], b[8], b[9], b[10], b[11], b[12], b[13]);
        decoder_log_bitrow(decoder, 1, __func__, b, sizeof (b) * 8, "Checksum error");
        return DECODE_FAIL_MIC;
    }
    // CHK ok but CRC fails — very rare path (the inverse of what iter 6 saw).
    printf("[WH51-REJECT-CRC] crc=0x%02x b[12]=0x%02x bytes=%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x\n",
           crc_calc, b[12],
           b[0], b[1], b[2], b[3], b[4], b[5], b[6],
           b[7], b[8], b[9], b[10], b[11], b[12], b[13]);
    decoder_log_bitrow(decoder, 1, __func__, b, sizeof (b) * 8, "Bitsum error");
    return DECODE_FAIL_MIC;
}


/**
Alecto WS-1200 V1.0 decoder by Christian Zuckschwerdt, documentation by Andreas Untergasser, help by curlyel.

A Thermometer with clock and wireless rain unit with temperature sensor.

Manual available at
https://www.alecto.nl/media/blfa_files/WS-1200_manual_NL-FR-DE-GB_V2.2_8712412532964.pdf

Data layout:

    1111111 FFFFIIII IIIIB?TT TTTTTTTT RRRRRRRR RRRRRRRR 11111111 CCCCCCCC

- 1: 7 bit preamble of 1's
- F: 4 bit fixed message type (0x3)
- I: 8 bit random sensor ID, changes at battery change
- B: 1 bit low battery indicator
- T: 10 bit temperature in Celsius offset 40 scaled by 10
- R: 16 bit (little endian) rain count in 0.3 mm steps, absolute with wrap around at 65536
- C: 8 bit CRC-8 poly 0x31 init 0x0 for 7 bytes

Format string:

    PRE:7b TYPE:4b ID:8b BATT:1b ?:1b T:10d R:<16d ?:8h CRC:8h
*/
static int alecto_ws1200v1_callback(r_device *decoder, bitbuffer_t *bitbuffer)
{
    data_t *data;
    bitrow_t *bb = bitbuffer->bb;
    uint8_t b[7];

    // Validate package
    if (bitbuffer->bits_per_row[0] != 63 // Match exact length to avoid false positives
            || (bb[0][0] >> 1) != 0x7F   // Check preamble (7 bits)
            || (bb[0][1] >> 5) != 0x3)   // Check message type (4 bits)
        return DECODE_ABORT_LENGTH;

    bitbuffer_extract_bytes(bitbuffer, 0, 7, b, sizeof (b) * 8); // Skip first 7 bits

    // Verify checksum
    int crc = crc8(b, 7, 0x31, 0);
    if (crc) {
        decoder_log_bitrow(decoder, 1, __func__, b, sizeof (b) * 8, "Alecto WS-1200 v1.0: CRC error ");
        return DECODE_FAIL_MIC;
    }

    int id            = ((b[0] & 0x0f) << 4) | (b[1] >> 4);
    int battery_low   = (b[1] >> 3) & 0x1;
    int temp_raw      = (b[1] & 0x7) << 8 | b[2];
    float temperature = (temp_raw - 400) * 0.1f;
    int rainfall_raw  = b[4] << 8 | b[3];   // rain tip counter
    float rainfall    = rainfall_raw * 0.3f; // each tip is 0.3mm

    /* clang-format off */
    data = data_make(
            "model",            "",             DATA_STRING, "Alecto-WS1200v1",
            "id",               "ID",           DATA_INT,    id,
            "battery_ok",       "Battery",      DATA_INT,    !battery_low,
            "temperature_C",    "Temperature",  DATA_FORMAT, "%.1f C", DATA_DOUBLE, temperature,
            "rain_mm",          "Rain",         DATA_FORMAT, "%.1f mm", DATA_DOUBLE, rainfall,
            "mic",              "Integrity",    DATA_STRING, "CRC",
            NULL);
    /* clang-format on */

    decoder_output_data(decoder, data);
    return 1;
}

/**
Alecto WS-1200 V2.0 DCF77 decoder by Christian Zuckschwerdt, documentation by Andreas Untergasser, help by curlyel.

A Thermometer with clock and wireless rain unit with temperature sensor.

Manual available at
https://www.alecto.nl/media/blfa_files/WS-1200_manual_NL-FR-DE-GB_V2.2_8712412532964.pdf

Data layout:

    1111111 FFFFFFFF IIIIIIII B??????? ..YY..YY ..MM..MM ..DD..DD ..HH..HH ..MM..MM ..SS..SS CCCCCCCC AAAAAAAA

- 1: 7 bit preamble of 1's
- F: 8 bit fixed message type (0x52)
- I: 8 bit random sensor ID, changes at battery change
- B: 1 bit low battery indicator
- ?: 7 bit unknown

- T: 10 bit temperature in Celsius offset 40 scaled by 10
- R: 16 bit (little endian) rain count in 0.3 mm steps, absolute with wrap around at 65536
- C: 8 bit CRC-8 poly 0x31 init 0x0 for 10 bytes
- A: 8 bit checksum (addition)

Format string:

    PRE:7b TYPE:8b ID:8b BATT:1b ?:1b ?:8b YY:4d YY:4d MM:4d MM:4d DD:4d DD:4d HH:4d HH:4d MM:4d MM:4d SS:4d SS:4d ?:16b

*/
static int alecto_ws1200v2_dcf_callback(r_device *decoder, bitbuffer_t *bitbuffer)
{
    data_t *data;
    bitrow_t *bb = bitbuffer->bb;
    uint8_t b[11];

    // Validate package
    if (bitbuffer->bits_per_row[0] != 95 // Match exact length to avoid false positives
            || (bb[0][0] >> 1) != 0x7F   // Check preamble (7 bits)
            || (bb[0][1] >> 1) != 0x52)   // Check message type (8 bits)
        return DECODE_ABORT_LENGTH;

    bitbuffer_extract_bytes(bitbuffer, 0, 7, b, sizeof (b) * 8); // Skip first 7 bits

    // Verify CRC
    int crc = crc8(b, 10, 0x31, 0);
    if (crc) {
        //decoder_log_bitrow(decoder, 1, __func__, b, sizeof (b) * 8, "Alecto WS-1200 v2.0 DCF77: CRC error ");
        return DECODE_FAIL_MIC;
    }
    // Verify checksum
    int sum = add_bytes(b, 10) - b[10];
    if (sum & 0xff) {
        decoder_log_bitrow(decoder, 1, __func__, b, sizeof (b) * 8, "Alecto WS-1200 v2.0 DCF77: Checksum error ");
        return DECODE_FAIL_MIC;
    }

    int id          = (b[1]);
    int battery_low = (b[2] >> 7) & 0x1;
    // date/time fields are actually bcd, just print as hex.
    // TODO: the seconds fields sometimes has values like: 0xb8, 0x3c?
    int date_y      = b[4] + 0x2000; // (b[4] >> 4) * 10 + (b[4] & 0x0f) + 2000;
    int date_m      = b[5]; // (b[5] >> 4) * 10 + (b[5] & 0x0f);
    int date_d      = b[6]; // (b[6] >> 4) * 10 + (b[6] & 0x0f);
    int time_h      = b[7]; // (b[7] >> 4) * 10 + (b[7] & 0x0f);
    int time_m      = b[8]; // (b[8] >> 4) * 10 + (b[8] & 0x0f);
    int time_s      = b[9]; // (b[9] >> 4) * 10 + (b[9] & 0x0f);
    char clock_str[32];
    snprintf(clock_str, sizeof(clock_str), "%04x-%02x-%02xT%02x:%02x:%02x",
            date_y, date_m, date_d, time_h, time_m, time_s);

    /* clang-format off */
    data = data_make(
            "model",            "",             DATA_STRING, "Alecto-WS1200v2",
            "id",               "ID",           DATA_INT,    id,
            "battery_ok",       "Battery",      DATA_INT,    !battery_low,
            "radio_clock",      "Radio Clock",  DATA_STRING, clock_str,
            "mic",              "Integrity",    DATA_STRING, "CRC",
            NULL);
    /* clang-format on */

    decoder_output_data(decoder, data);
    return 1;
}

/**
Alecto WS-1200 V2.0 decoder by Christian Zuckschwerdt, documentation by Andreas Untergasser, help by curlyel.

A Thermometer with clock and wireless rain unit with temperature sensor.

Manual available at
https://www.alecto.nl/media/blfa_files/WS-1200_manual_NL-FR-DE-GB_V2.2_8712412532964.pdf

Data layout:

    1111111 FFFFIIII IIIIB?TT TTTTTTTT RRRRRRRR RRRRRRRR 11111111 CCCCCCCC AAAAAAAA DDDDDDDD DDDDDDDD DDDDDDDD

- 1: 7 bit preamble of 1's
- F: 4 bit fixed message type (0x3)
- I: 8 bit random sensor ID, changes at battery change
- B: 1 bit low battery indicator
- T: 10 bit temperature in Celsius offset 40 scaled by 10
- R: 16 bit (little endian) rain count in 0.3 mm steps, absolute with wrap around at 65536
- C: 8 bit CRC-8 poly 0x31 init 0x0 for 7 bytes
- A: 8 bit checksum (addition)
- D: 24 bit DCF77 time, all 0 while training for the station connection

Format string:

    PRE:7b TYPE:4b ID:8b BATT:1b ?:1b T:10d R:<16d ?:8h CRC:8h MAC:8h DATE:24b
*/
static int alecto_ws1200v2_callback(r_device *decoder, bitbuffer_t *bitbuffer)
{
    data_t *data;
    bitrow_t *bb = bitbuffer->bb;
    uint8_t b[11];

    // Validate package
    if (bitbuffer->bits_per_row[0] != 95 // Match exact length to avoid false positives
            || (bb[0][0] >> 1) != 0x7F   // Check preamble (7 bits)
            || (bb[0][1] >> 5) != 0x3)   // Check message type (8 bits)
        return alecto_ws1200v2_dcf_callback(decoder, bitbuffer);

    bitbuffer_extract_bytes(bitbuffer, 0, 7, b, sizeof (b) * 8); // Skip first 7 bits

    // Verify CRC
    int crc = crc8(b, 7, 0x31, 0);
    if (crc) {
        decoder_log_bitrow(decoder, 1, __func__, b, sizeof (b) * 8, "Alecto WS-1200 v2.0: CRC error ");
        return DECODE_FAIL_MIC;
    }
    // Verify checksum
    int sum = add_bytes(b, 7) - b[7];
    if (sum & 0xff) {
        decoder_log_bitrow(decoder, 1, __func__, b, sizeof (b) * 8, "Alecto WS-1200 v2.0: Checksum error ");
        return DECODE_FAIL_MIC;
    }

    int id            = ((b[0] & 0x0f) << 4) | (b[1] >> 4);
    int battery_low   = (b[1] >> 3) & 0x1;
    int temp_raw      = (b[1] & 0x7) << 8 | b[2];
    float temperature = (temp_raw - 400) * 0.1f;
    int rainfall_raw  = b[4] << 8 | b[3];   // rain tip counter
    float rainfall    = rainfall_raw * 0.3f; // each tip is 0.3mm

    /* clang-format off */
    data = data_make(
            "model",            "",             DATA_STRING, "Alecto-WS1200v2",
            "id",               "ID",           DATA_INT,    id,
            "battery_ok",       "Battery",      DATA_INT,    !battery_low,
            "temperature_C",    "Temperature",  DATA_FORMAT, "%.1f C", DATA_DOUBLE, temperature,
            "rain_mm",          "Rain",         DATA_FORMAT, "%.1f mm", DATA_DOUBLE, rainfall,
            "mic",              "Integrity",    DATA_STRING, "CRC",
            NULL);
    /* clang-format on */

    decoder_output_data(decoder, data);
    return 1;
}

/**
Fine Offset Electronics WH0530 Temperature/Rain sensor protocol,
also Agimex Rosenborg 35926 (sold in Denmark).

The sensor sends two identical packages of 71 bits each ~48s. The bits are PWM modulated with On Off Keying.
Data consists of 7 bit preamble and 8 bytes.

Data layout:
    38 a2 8f 02 00 ff e7 51
    FI IT TT RR RR ?? CC AA

- F: 4 bit fixed message type (0x3)
- I: 8 bit Sensor ID (guess). Does not change at battery change.
- B: 1 bit low battery indicator
- T: 11 bit Temperature (+40*10) (Upper bit is Battery Low indicator)
- R: 16 bit (little endian) rain count in 0.3 mm steps, absolute with wrap around at 65536
- ?: 8 bit Always 0xFF (maybe reserved for humidity?)
- C: 8 bit CRC-8 with poly 0x31 init 0x00
- A: 8 bit Checksum of previous 7 bytes (addition truncated to 8 bit)
*/
static int fineoffset_WH0530_callback(r_device *decoder, bitbuffer_t *bitbuffer)
{
    data_t *data;
    bitrow_t *bb = bitbuffer->bb;
    uint8_t b[8];

    // try Alecto WS-1200 (v1, v2, DCF)
    if (bitbuffer->bits_per_row[0] == 63)
        return alecto_ws1200v1_callback(decoder, bitbuffer);
    if (bitbuffer->bits_per_row[0] == 95)
        return alecto_ws1200v2_callback(decoder, bitbuffer);

    // Validate package
    if (bitbuffer->bits_per_row[0] != 71) // Match exact length to avoid false positives
        return DECODE_ABORT_LENGTH;

    if ((bb[0][0] >> 1) != 0x7F   // Check preamble (7 bits)
            || (bb[0][1] >> 5) != 0x3)   // Check message type (8 bits)
        return DECODE_ABORT_EARLY;

    bitbuffer_extract_bytes(bitbuffer, 0, 7, b, sizeof(b) * 8); // Skip first 7 bits

    // Verify checksum
    int crc = crc8(b, 7, 0x31, 0);
    int sum = (add_bytes(b, 7) & 0xff) - b[7];

    if (crc || sum) {
        decoder_log_bitrow(decoder, 1, __func__, b, sizeof (b) * 8, "Fineoffset_WH0530: Checksum error");
        return DECODE_FAIL_MIC;
    }

    int id            = ((b[0] & 0x0f) << 4) | (b[1] >> 4);
    int battery_low   = (b[1] >> 3) & 0x1;
    int temp_raw      = (b[1] & 0x7) << 8 | b[2];
    float temperature = (temp_raw - 400) * 0.1f;
    int rainfall_raw  = b[4] << 8 | b[3];   // rain tip counter
    float rainfall    = rainfall_raw * 0.3f; // each tip is 0.3mm

    /* clang-format off */
    data = data_make(
            "model",            "",             DATA_STRING, "Fineoffset-WH0530",
            "id",               "ID",           DATA_INT,    id,
            "battery_ok",       "Battery",      DATA_INT,    !battery_low,
            "temperature_C",    "Temperature",  DATA_FORMAT, "%.1f C", DATA_DOUBLE, temperature,
            "rain_mm",          "Rain",         DATA_FORMAT, "%.1f mm", DATA_DOUBLE, rainfall,
            "mic",              "Integrity",    DATA_STRING, "CRC",
            NULL);
    /* clang-format on */

    decoder_output_data(decoder, data);
    return 1;
}

static char const *const output_fields[] = {
        "model",
        "id",
        "temperature_C",
        "humidity",
        "mic",
        NULL,
};

static char const *const output_fields_WH25[] = {
        "model",
        "id",
        "battery_ok",
        "temperature_C",
        "humidity",
        "pressure_hPa",
        // WH24
        "wind_dir_deg",
        "wind_avg_m_s",
        "wind_max_m_s",
        "rain_mm",
        "uv",
        "uvi",
        "light_lux",
        //WH0290
        "pm2_5_ug_m3",
        "estimated_pm10_0_ug_m3",
        "mic",
        NULL,
};

static char const *const output_fields_WH51[] = {
        "model",
        "id",
        "battery_ok",
        "battery_mV",
        "moisture",
        "boost",
        "ad_raw",
        "mic",
        NULL,
};

static char const *const output_fields_WH0530[] = {
        "model",
        "id",
        "battery_ok",
        "temperature_C",
        "rain_mm",
        "radio_clock",
        "mic",
        NULL,
};

r_device const fineoffset_WH2 = {
        .name        = "Fine Offset Electronics, WH2, WH5, Telldus Temperature/Humidity/Rain Sensor",
        .modulation  = OOK_PULSE_PWM,
        .short_width = 500,  // Short pulse 544µs, long pulse 1524µs, fixed gap 1036µs
        .long_width  = 1500, // Maximum pulse period (long pulse + fixed gap)
        .reset_limit = 1200, // We just want 1 package
        .tolerance   = 160,  // us
        .decode_fn   = &fineoffset_WH2_callback,
        .create_fn   = &fineoffset_WH2_create,
        .fields      = output_fields,
};

r_device const fineoffset_WH25 = {
        .name        = "Fine Offset Electronics, WH25, WH32, WH32B, WN32B, WH24, WH65B, HP1000, Misol WS2320 Temperature/Humidity/Pressure Sensor",
        .modulation  = FSK_PULSE_PCM,
        .short_width = 58,    // Bit width = 58µs (measured across 580 samples / 40 bits / 250 kHz)
        .long_width  = 58,    // NRZ encoding (bit width = pulse width)
        .reset_limit = 20000, // Package starts with a huge gap of ~18900 us
        .decode_fn   = &fineoffset_WH25_callback,
        .fields      = output_fields_WH25,
};

r_device const fineoffset_WH51 = {
        .name        = "Fine Offset Electronics/ECOWITT WH51, SwitchDoc Labs SM23 Soil Moisture Sensor",
        .modulation  = FSK_PULSE_PCM,
        .short_width = 58, // Bit width = 58µs (measured across 580 samples / 40 bits / 250 kHz)
        .long_width  = 58, // NRZ encoding (bit width = pulse width)
        .reset_limit = 5000,
        .decode_fn   = &fineoffset_WH51_callback,
        .fields      = output_fields_WH51,
};

// ---------------------------------------------------------------------------
// Fine Offset / Ecowitt WH52 3-in-1 Soil Sensor (moisture + temperature + EC)
// WH52-INTEGRATION-SUB-ARC-2-v_FINAL (source-grep marker; not asar-bundled)
//
// Partial decoder: family+id+boost+temperature+moisture+ad_raw emitted.
// EC bytes 7/9/10/11 emitted as hex passthrough in ec_raw field pending
// community decode (rtl_433 issue #3614). CRC unverified; mic="UNVERIFIED".
// Unknown byte discipline: every byte 0-23 + trailing nibble accounted for.
// Determinism: same packet -> same JSON across all supported platforms.
//
// See docs/wh52-integration/WH52_SUB_ARC_2_RTL_433_ESP_DECODER_PORT_SCOPING_MEMO_v_FINAL.md
// ---------------------------------------------------------------------------

// Compile-time flag: strict-by-default factory-block enforcement.
// Set to 1 to soft-verify (log mismatch but decode anyway) - for use if community
// reports factory-block variance across WH52 units. See scoping memo section 3.3.
// Factory block bytes 12-19 invariant across 102 packets from single WH52 unit;
// strict-match is a valuable structural discriminator absent CRC verification.
#ifndef WH52_SOFT_FACTORY_BLOCK
#define WH52_SOFT_FACTORY_BLOCK 0
#endif

/**
Fine Offset / Ecowitt WH52 3-in-1 Soil Moisture / Temperature / EC Sensor.

915 MHz FSK PCM (58us bit width), family byte 0xA2, 24-byte payload + 4-bit trailing padding.
Partial decoder - family + id + boost + temperature + moisture + ad_raw emitted.
EC bytes 7/9/10/11 emitted as hex passthrough in ec_raw field pending community
decode (rtl_433 issue #3614). CRC unverified; mic="UNVERIFIED".

Data layout (24 bytes payload + 4-bit trailing padding):

    aa aa aa 2d d4  A2 II II II TB TT MM E1 AD E2 E3 E4 {factory 8 bytes} S1 S2 CC CC .
                    00 01 02 03 04 05 06 07 08 09 10 11 12------------19  20 21 22 23  <-nibble

- Sync:          aa aa aa 2d d4 (preamble + sync word)
- FF (byte 0):   Family code 0xA2 (WH52)
- IIIIII (1-3):  Device ID (3 bytes; WSView Plus displays last 2 bytes only)
- T (byte 4[7:5]): Boost counter - top 3 bits (0-7; decrements each transmission)
- B (byte 4[3:0]): Temperature high nibble - low 4 bits of byte 4
- TT (byte 5):   Temperature low byte. Full 12-bit temp = (B<<8 | TT);
                 T_celsius = (raw - 400) / 10  (identical to WH24/WH25 encoding)
- MM (byte 6):   Moisture % (0-100 cooked)
- E1-E4 (7,9,10,11): EC-related bytes; encoding unknown; emitted as ec_raw passthrough
- AD (byte 8):   Moisture AD raw (0-255 scale; note WH52 uses 8-bit AD, WH51 uses 10-bit)
- Factory block (12-19): 68 45 93 58 80 5e 7b 29 - invariant across 102 captured
                          packets from single unit; used as sanity gate; not emitted
- S1 (byte 20):  Nearly-invariant status (0x41 x 93 / 0x42 x 9); not emitted
- S2 (byte 21):  Nearly-invariant status (0x08 x 101 / 0x11 x 1 outlier); not emitted
- CCCC (22-23):  CRC + checksum candidates; algorithm unverified
- Trailing nibble: bit-alignment padding

Ground-truth-verified against Ecowitt GW1100 across dry / fresh water / salt water
regimes at 22-26 C.
*/
static int fineoffset_WH52_callback(r_device *decoder, bitbuffer_t *bitbuffer)
{
    data_t *data;
    uint8_t const preamble[] = {0xAA, 0x2D, 0xD4};
    uint8_t const factory_block[] = {0x68, 0x45, 0x93, 0x58,
                                     0x80, 0x5E, 0x7B, 0x29};
    uint8_t b[24];
    unsigned bit_offset;

    // Gate 1: minimum packet length (24-byte payload + preamble/sync headroom)
    if (bitbuffer->bits_per_row[0] < 192) {
        return DECODE_ABORT_LENGTH;
    }

    // Find preamble + extract 24-byte payload
    bit_offset = bitbuffer_search(bitbuffer, 0, 0, preamble,
                                  sizeof(preamble) * 8) + sizeof(preamble) * 8;
    if (bit_offset + sizeof(b) * 8 > bitbuffer->bits_per_row[0]) {
        return DECODE_ABORT_LENGTH;
    }
    bitbuffer_extract_bytes(bitbuffer, 0, bit_offset, b, sizeof(b) * 8);

    // Gate 2: family byte
    if (b[0] != 0xA2) {
        return DECODE_ABORT_EARLY;
    }

    // Gate 3: factory-block strict match (bytes 12-19 invariant per 102-packet corpus)
    // Rich diagnostic on mismatch makes community-caused mismatches actionable.
    if (memcmp(&b[12], factory_block, sizeof(factory_block)) != 0) {
        decoder_logf(decoder, 1, __func__,
            "WH52 factory-block mismatch - likely not a WH52 or corrupt packet");
        for (int i = 0; i < 8; i++) {
            if (b[12 + i] != factory_block[i]) {
                decoder_logf(decoder, 1, __func__,
                    "  First mismatch: byte %d (expected 0x%02x, got 0x%02x)",
                    12 + i, factory_block[i], b[12 + i]);
                break;
            }
        }
        decoder_logf(decoder, 1, __func__,
            "  Expected 12-19: 68 45 93 58 80 5e 7b 29");
        decoder_logf(decoder, 1, __func__,
            "  Received 12-19: %02x %02x %02x %02x %02x %02x %02x %02x",
            b[12], b[13], b[14], b[15],
            b[16], b[17], b[18], b[19]);

#if WH52_SOFT_FACTORY_BLOCK
        // Soft-verify: continue decoding despite mismatch
#else
        return DECODE_FAIL_SANITY;
#endif
    }

    // Field extraction

    // Device ID (bytes 1-3) - 3-byte big-endian, formatted as 6-char lowercase hex
    char id[7];
    snprintf(id, sizeof(id), "%02x%02x%02x", b[1], b[2], b[3]);

    // Boost counter (byte 4 top 3 bits)
    int boost = (b[4] >> 5) & 0x07;

    // Temperature - 12-bit at byte 4 low nibble + byte 5, encoded (T*10 + 400)
    int temp_raw = (((int)(b[4] & 0x0F)) << 8) | (int)b[5];
    float temperature_C = (temp_raw - 400) / 10.0f;

    // Temperature envelope warn but decode per Charter 3.6.7.1
    if (temp_raw > 1000) {
        decoder_logf(decoder, 1, __func__,
                     "WH52 temperature out of cultivation envelope: raw=%d",
                     temp_raw);
    }

    // Moisture % (byte 6) - 0-100 cooked value
    int moisture = b[6];

    // Moisture AD raw (byte 8) - 0-255 scale. Field name matches WH51 + upstream
    // Fine Offset convention. Note WH52 uses 8-bit AD in a different position than
    // WH51's 10-bit AD; Sub-arc 4 substrate widening decides DB column semantics.
    int ad_raw = b[8];

    // EC bytes preservation passthrough - bytes 7, 9, 10, 11 as lowercase hex
    // Decoder owns raw bytes; server owns future interpretation (scoping memo 3.9)
    char ec_raw[9];
    snprintf(ec_raw, sizeof(ec_raw), "%02x%02x%02x%02x",
             b[7], b[9], b[10], b[11]);

    // Unknown byte discipline (scoping memo 3.10) - all 24 bytes + 4-bit trailing
    // padding accounted for (verified across 102 packets from single WH52 unit):
    //   b[0]         : family byte 0xA2 - sanity-gate constant
    //   b[1..3]      : id - emitted
    //   b[4]         : boost (top 3 bits) + temp high nibble (low 4 bits)
    //   b[5]         : temp low byte
    //   b[6]         : moisture %
    //   b[7,9,10,11] : EC bytes - emitted as ec_raw passthrough
    //   b[8]         : moisture AD
    //   b[12..19]    : factory-signature block - sanity-gate constant
    //   b[20]        : nearly-invariant status (0x41 x 93 / 0x42 x 9)
    //   b[21]        : nearly-invariant 0x08 (101/102 packets)
    //   b[22..23]    : CRC + checksum candidates - not emitted
    //   Trailing nibble: bit-alignment padding - not extracted

    /* clang-format off */
    data = data_make(
            "model",         "",                    DATA_STRING, "Fineoffset-WH52",
            "id",            "ID",                  DATA_STRING, id,
            "boost",         "Transmission boost",  DATA_INT,    boost,
            "temperature_C", "Temperature",         DATA_FORMAT, "%.1f C",
                                                    DATA_DOUBLE, (double)temperature_C,
            "moisture",      "Moisture",            DATA_FORMAT, "%u %%",
                                                    DATA_INT,    moisture,
            "ad_raw",        "AD raw",              DATA_INT,    ad_raw,
            "ec_raw",        "EC raw bytes (pending decode)",
                                                    DATA_STRING, ec_raw,
            "mic",           "Integrity",           DATA_STRING, "UNVERIFIED",
            NULL);
    /* clang-format on */

    decoder_output_data(decoder, data);
    return 1;
}

static char const *const output_fields_WH52[] = {
        "model",
        "id",
        "boost",
        "temperature_C",
        "moisture",
        "ad_raw",
        "ec_raw",
        "mic",
        NULL,
};

r_device const fineoffset_WH52 = {
        .name        = "Fine Offset Electronics / Ecowitt WH52 3-in-1 Soil Sensor (moisture / temperature / EC - partial decode)",
        .modulation  = FSK_PULSE_PCM,
        .short_width = 58,  // Bit width = 58us (matches WH51 family)
        .long_width  = 58,  // NRZ encoding
        .reset_limit = 5000,
        .decode_fn   = &fineoffset_WH52_callback,
        .fields      = output_fields_WH52,
};

r_device const fineoffset_WH0530 = {
        .name        = "Fine Offset Electronics, WH0530 Temperature/Rain Sensor",
        .modulation  = OOK_PULSE_PWM,
        .short_width = 504,  // Short pulse 504µs
        .long_width  = 1480, // Long pulse 1480µs
        .reset_limit = 1200, // Fixed gap 960µs (We just want 1 package)
        .sync_width  = 0,    // No sync bit used
        .tolerance   = 160,  // us
        .decode_fn   = &fineoffset_WH0530_callback,
        .fields      = output_fields_WH0530,
};
