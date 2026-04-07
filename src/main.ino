
#ifndef BOARD_HAS_PSRAM
#error "Please enable PSRAM, Arduino IDE -> tools -> PSRAM -> OPI !!!"
#endif

#include <Arduino.h>
#include "epd_driver.h"
#include "firasans.h"
#include "esp_adc_cal.h"
#include <FS.h>
#include <SPI.h>
#include <SD.h>
#include <SensorPCF8563.hpp>
#include <WiFi.h>
#include <esp_sntp.h>
#include "utilities.h"
#include "setting.h"
#include <HTTPClient.h>
#include <ArduinoJson.h>
#include <ArduinoWebsockets.h>

using namespace websockets;

static const char MITTOG_ROOT_CA[] = R"CERT(
-----BEGIN CERTIFICATE-----
MIIEkjCCA3qgAwIBAgITBn+USionzfP6wq4rAfkI7rnExjANBgkqhkiG9w0BAQsFADCBmDELMAkG
A1UEBhMCVVMxEDAOBgNVBAgTB0FyaXpvbmExEzARBgNVBAcTClNjb3R0c2RhbGUxJTAjBgNVBAoT
HFN0YXJmaWVsZCBUZWNobm9sb2dpZXMsIEluYy4xOzA5BgNVBAMTMlN0YXJmaWVsZCBTZXJ2aWNl
cyBSb290IENlcnRpZmljYXRlIEF1dGhvcml0eSAtIEcyMB4XDTE1MDUyNTEyMDAwMFoXDTM3MTIz
MTAxMDAwMFowOTELMAkGA1UEBhMCVVMxDzANBgNVBAoTBkFtYXpvbjEZMBcGA1UEAxMQQW1hem9u
IFJvb3QgQ0EgMTCCASIwDQYJKoZIhvcNAQEBBQADggEPADCCAQoCggEBALJ4gHHKeNXjca9HgFB0
fW7Y14h29Jlo91ghYPl0hAEvrAIthtOgQ3pOsqTQNroBvo3bSMgHFzZM9O6II8c+6zf1tRn4SWiw
3te5djgdYZ6k/oI2peVKVuRF4fn9tBb6dNqcmzU5L/qwIFAGbHrQgLKm+a/sRxmPUDgH3KKHOVj4
utWp+UhnMJbulHheb4mjUcAwhmahRWa6VOujw5H5SNz/0egwLX0tdHA114gk957EWW67c4cX8jJG
KLhD+rcdqsq08p8kDi1L93FcXmn/6pUCyziKrlA4b9v7LWIbxcceVOF34GfID5yHI9Y/QCB/IIDE
gEw+OyQmjgSubJrIqg0CAwEAAaOCATEwggEtMA8GA1UdEwEB/wQFMAMBAf8wDgYDVR0PAQH/BAQD
AgGGMB0GA1UdDgQWBBSEGMyFNOy8DJSULghZnMeyEE4KCDAfBgNVHSMEGDAWgBScXwDfqgHXMCs4
iKK4bUqc8hGRgzB4BggrBgEFBQcBAQRsMGowLgYIKwYBBQUHMAGGImh0dHA6Ly9vY3NwLnJvb3Rn
Mi5hbWF6b250cnVzdC5jb20wOAYIKwYBBQUHMAKGLGh0dHA6Ly9jcnQucm9vdGcyLmFtYXpvbnRy
dXN0LmNvbS9yb290ZzIuY2VyMD0GA1UdHwQ2MDQwMqAwoC6GLGh0dHA6Ly9jcmwucm9vdGcyLmFt
YXpvbnRydXN0LmNvbS9yb290ZzIuY3JsMBEGA1UdIAQKMAgwBgYEVR0gADANBgkqhkiG9w0BAQsF
AAOCAQEAYjdCXLwQtT6LLOkMm2xF4gcAevnFWAu5CIw+7bMlPLVvUOTNNWqnkzSWMiGpSESrnO09
tKpzbeR/FoCJbM8oAxiDR3mjEH4wW6w7sGDgd9QIpuEdfF7Au/maeyKdpwAJfqxGF4PcnCZXmTA5
YpaP7dreqsXMGz7KQ2hsVxa81Q4gLv7/wmpdLqBKbRRYh5TmOTFffHPLkIhqhBGWJ6bt2YFGpn6j
cgAKUj6DiAdjd4lpFw85hdKrCEVN0FE6/V1dN2RMfjCyVSRCnTawXZwXgWHxyvkQAiSr6w10kY17
RSlQOYiypok1JR4UakcjMS9cmvqtmg5iUaQqqcT5NJ0hGA==
-----END CERTIFICATE-----
)CERT";

const char *ntpServer1 = "pool.ntp.org";
const char *ntpServer2 = "time.nist.gov";
const char *time_zone = "CET-1CEST,M3.5.0/2,M10.5.0/3";

SensorPCF8563 rtc;
// TouchDrvGT911 touch;

uint8_t *framebuffer = NULL;
bool touchOnline = false;

constexpr uint32_t UPDATE_INTERVAL_MS = 5UL * 60UL * 1000UL;
constexpr uint32_t FULL_REFRESH_EVERY_UPDATES = 12;
constexpr uint32_t WIFI_CONNECT_TIMEOUT_MS = 15000UL;

constexpr uint8_t COLOR_WHITE = 0xFF;
constexpr uint8_t COLOR_PANEL = 0xF0;
constexpr uint8_t COLOR_GRID = 0xD0;
constexpr uint8_t COLOR_BAR_BG = 0xE4;
constexpr uint8_t COLOR_BAR_FG = 0x70;
constexpr uint8_t COLOR_TEXT = 0x00;

constexpr int32_t CARD_GAP = 24;
constexpr int32_t SCREEN_MARGIN = 24;
constexpr int32_t TOP_CARD_HEIGHT = 132;
constexpr int32_t TABLE_TOP = 176;
constexpr int32_t TABLE_HEIGHT = EPD_HEIGHT - TABLE_TOP - SCREEN_MARGIN;
constexpr int32_t MAX_TABLE_ROWS = 34;
constexpr int32_t MAX_ROWS_PER_COLUMN = 17;
constexpr int32_t PRICE_TABLE_COLUMNS = 2;
constexpr int32_t ACTIVE_PRICE_TABLE_COLUMNS = 2;
constexpr int32_t MAX_SUPPLIER_TARIFFS = 16;
constexpr int32_t MAX_TARIFF_HOURS = 24;
constexpr int32_t MAX_TRAIN_DEPARTURES = 6;
constexpr float FIXED_PRICE_PER_HOUR = 0.1837f;
constexpr float EUR_TO_DKK = 7.46f;
constexpr uint32_t COMMUTE_API_MIN_INTERVAL_MS = 10UL * 60UL * 1000UL;
constexpr int32_t UPDATE_CARD_WIDTH = 260;
constexpr int32_t COMMUTE_CARD_X = SCREEN_MARGIN + UPDATE_CARD_WIDTH + CARD_GAP;
constexpr int32_t COMMUTE_CARD_WIDTH = 300;
constexpr int32_t TRAIN_CARD_WIDTH = 300;
constexpr int32_t BATTERY_AREA_WIDTH = 96;
constexpr int32_t BATTERY_AREA_HEIGHT = 18;
constexpr int32_t BATTERY_AREA_TOP = 3;
constexpr uint8_t BATTERY_SAMPLES = 8;
constexpr uint64_t LOOPDELAY_S = 10000UL;

const Rect_t UPDATE_CARD_AREA = {
    .x = SCREEN_MARGIN,
    .y = SCREEN_MARGIN,
    .width = UPDATE_CARD_WIDTH,
    .height = TOP_CARD_HEIGHT,
};

const Rect_t COMMUTE_CARD_AREA = {
    .x = COMMUTE_CARD_X,
    .y = SCREEN_MARGIN,
    .width = COMMUTE_CARD_WIDTH,
    .height = TOP_CARD_HEIGHT,
};

const Rect_t PRICE_TABLE_AREA = {
    .x = SCREEN_MARGIN,
    .y = TABLE_TOP,
    .width = EPD_WIDTH - SCREEN_MARGIN * 2 - TRAIN_CARD_WIDTH - CARD_GAP,
    .height = TABLE_HEIGHT,
};

const Rect_t TRAIN_CARD_AREA = {
    .x = PRICE_TABLE_AREA.x + PRICE_TABLE_AREA.width + CARD_GAP,
    .y = TABLE_TOP,
    .width = TRAIN_CARD_WIDTH,
    .height = TABLE_HEIGHT,
};

const Rect_t BATTERY_AREA = {
    .x = EPD_WIDTH - SCREEN_MARGIN - BATTERY_AREA_WIDTH,
    .y = BATTERY_AREA_TOP,
    .width = BATTERY_AREA_WIDTH,
    .height = BATTERY_AREA_HEIGHT,
};

uint32_t last_update_ms = 0;
uint32_t partial_update_count = 0;
bool force_full_refresh = true;
uint32_t last_commute_api_call_ms = 0;
int last_commute_api_minutes = -1;
int vref = 1100;
esp_adc_cal_characteristics_t battery_adc_chars = {};
char buf[128];

bool found_rtc = false;

struct PowerPriceRow
{
    char hour_label[6];
    float price;
};

struct SupplierTariff
{
    char code[24];
    char note[48];
    char valid_from[16];
    char valid_to[16];
    float prices_incl_vat[MAX_TARIFF_HOURS];
    int price_count;
};

struct TrainDepartureRow
{
    char time_label[6];
    char destination[11];
    char track[8];
};

struct DashboardState
{
    char time_text[16];
    char date_text[16];
    char commute_minutes[8];
    uint16_t battery_voltage_mv;
    uint8_t battery_percent;
    int row_count;
    PowerPriceRow rows[MAX_TABLE_ROWS];
    int train_departure_count;
    TrainDepartureRow train_departures[MAX_TRAIN_DEPARTURES];
};

DashboardState last_dashboard_state = {};
bool has_last_dashboard_state = false;
PowerPriceRow cached_power_price_rows[MAX_TABLE_ROWS] = {};
int cached_power_price_row_count = 0;
bool has_cached_power_price_hour = false;
char cached_power_price_hour_key[14] = {0};
SupplierTariff radius_tariffs[MAX_SUPPLIER_TARIFFS] = {};
int radius_tariff_count = 0;
bool radius_tariffs_loaded = false;
char radius_tariffs_updated_at[40] = {0};
TrainDepartureRow cached_train_departures[MAX_TRAIN_DEPARTURES] = {};
int cached_train_departure_count = 0;
bool has_cached_train_departures = false;

static bool waitForWiFiConnection(uint32_t timeout_ms)
{
    uint32_t start_ms = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - start_ms < timeout_ms)
    {
        delay(250);
    }

    return WiFi.status() == WL_CONNECTED;
}

static void printRadiusTariffsSummary()
{
    Serial.printf("Radius tariffs loaded: %d\n", radius_tariff_count);
    if (radius_tariffs_updated_at[0] != '\0')
    {
        Serial.printf("Tariffs updated at: %s\n", radius_tariffs_updated_at);
    }

    for (int tariff_index = 0; tariff_index < radius_tariff_count; tariff_index++)
    {
        const SupplierTariff &tariff = radius_tariffs[tariff_index];
        Serial.printf("%d: %s | %s | %s -> %s | %d prices\n",
                      tariff_index + 1,
                      tariff.code,
                      tariff.note,
                      tariff.valid_from,
                      tariff.valid_to,
                      tariff.price_count);
    }
}

static bool isRadiusSupplier(const char *supplier_name)
{
    return supplier_name != nullptr && strstr(supplier_name, "Radius") != nullptr;
}

static bool extractDateKey(const char *date_time_text, char *date_key, size_t date_key_size)
{
    if (date_time_text == nullptr || date_key == nullptr || date_key_size < 11 || strlen(date_time_text) < 10)
    {
        return false;
    }

    memcpy(date_key, date_time_text, 10);
    date_key[10] = '\0';
    return true;
}

static int extractHourFromDateTime(const char *date_time_text)
{
    if (date_time_text == nullptr || strlen(date_time_text) < 13)
    {
        return -1;
    }

    int hour = (date_time_text[11] - '0') * 10 + (date_time_text[12] - '0');
    if (hour < 0 || hour >= MAX_TARIFF_HOURS)
    {
        return -1;
    }

    return hour;
}

static bool isTariffActiveForDate(const SupplierTariff &tariff, const char *date_key)
{
    if (date_key == nullptr || date_key[0] == '\0' || tariff.valid_from[0] == '\0')
    {
        return false;
    }

    if (strcmp(date_key, tariff.valid_from) < 0)
    {
        return false;
    }

    if (tariff.valid_to[0] != '\0' && strcmp(date_key, tariff.valid_to) >= 0)
    {
        return false;
    }

    return true;
}

static float buildRadiusTariffForDateTime(const char *date_time_text)
{
    if (!radius_tariffs_loaded)
    {
        return 0.0f;
    }

    char date_key[11];
    if (!extractDateKey(date_time_text, date_key, sizeof(date_key)))
    {
        return 0.0f;
    }

    int hour = extractHourFromDateTime(date_time_text);
    if (hour < 0)
    {
        return 0.0f;
    }

    float total_tariff = 0.0f;
    for (int tariff_index = 0; tariff_index < radius_tariff_count; tariff_index++)
    {
        const SupplierTariff &tariff = radius_tariffs[tariff_index];
        if (!isTariffActiveForDate(tariff, date_key))
        {
            continue;
        }
        if (hour >= tariff.price_count)
        {
            continue;
        }

        total_tariff += tariff.prices_incl_vat[hour];
    }

    return total_tariff;
}

static bool loadRadiusTariffs()
{
    radius_tariff_count = 0;
    radius_tariffs_loaded = false;
    radius_tariffs_updated_at[0] = '\0';

    if (WiFi.status() != WL_CONNECTED)
    {
        Serial.println("Skipping Radius tariff download: WiFi not connected.");
        return false;
    }

    HTTPClient http;
    http.begin("https://raw.githubusercontent.com/linnet/eltariffer/main/AllTariffs.json");
    http.setTimeout(20000);
    http.useHTTP10(true);
    int httpCode = http.GET();
    if (httpCode != HTTP_CODE_OK)
    {
        Serial.printf("Radius tariffs request failed: %d\n", httpCode);
        http.end();
        return false;
    }

    JsonDocument filter;
    filter["UpdatedAt"] = true;
    JsonObject supplier_filter = filter["Suppliers"].to<JsonArray>().add<JsonObject>();
    supplier_filter["Name"] = true;
    JsonObject tariff_filter = supplier_filter["Tariffs"].to<JsonArray>().add<JsonObject>();
    tariff_filter["Code"] = true;
    tariff_filter["Note"] = true;
    tariff_filter["ValidFrom"] = true;
    tariff_filter["ValidTo"] = true;
    tariff_filter["PricesInclVAT"] = true;

    String payload = http.getString();
    int payload_length = payload.length();
    JsonDocument doc;
    http.end();

    if (payload_length <= 0)
    {
        Serial.println("Radius tariffs response was empty.");
        return false;
    }

    DeserializationError error = deserializeJson(doc, payload, DeserializationOption::Filter(filter));
    if (error)
    {
        Serial.printf("Radius tariffs JSON parse failed: %s (payload bytes: %d)\n", error.c_str(), payload_length);
        return false;
    }

    Serial.printf("Radius tariffs payload bytes: %d\n", payload_length);

    snprintf(radius_tariffs_updated_at, sizeof(radius_tariffs_updated_at), "%s", doc["UpdatedAt"] | "");

    JsonArray suppliers = doc["Suppliers"].as<JsonArray>();
    if (suppliers.isNull())
    {
        Serial.println("Tariff response did not contain suppliers.");
        return false;
    }

    for (JsonObject supplier : suppliers)
    {
        const char *supplier_name = supplier["Name"] | "";
        if (!isRadiusSupplier(supplier_name))
        {
            continue;
        }

        Serial.printf("Matched tariff supplier: %s\n", supplier_name);

        JsonArray tariffs = supplier["Tariffs"].as<JsonArray>();
        for (JsonObject tariff : tariffs)
        {
            if (radius_tariff_count >= MAX_SUPPLIER_TARIFFS)
            {
                Serial.println("Radius tariff storage full, truncating results.");
                radius_tariffs_loaded = true;
                printRadiusTariffsSummary();
                return true;
            }

            SupplierTariff &stored_tariff = radius_tariffs[radius_tariff_count];
            memset(&stored_tariff, 0, sizeof(stored_tariff));
            snprintf(stored_tariff.code, sizeof(stored_tariff.code), "%s", tariff["Code"] | "");
            snprintf(stored_tariff.note, sizeof(stored_tariff.note), "%s", tariff["Note"] | "");
            snprintf(stored_tariff.valid_from, sizeof(stored_tariff.valid_from), "%s", tariff["ValidFrom"] | "");
            snprintf(stored_tariff.valid_to, sizeof(stored_tariff.valid_to), "%s", tariff["ValidTo"] | "");

            JsonArray prices = tariff["PricesInclVAT"].as<JsonArray>();
            int price_index = 0;
            for (JsonVariant price_value : prices)
            {
                if (price_index >= MAX_TARIFF_HOURS)
                {
                    break;
                }
                stored_tariff.prices_incl_vat[price_index] = price_value.as<float>();
                price_index++;
            }
            stored_tariff.price_count = price_index;
            radius_tariff_count++;
        }
    }

    radius_tariffs_loaded = radius_tariff_count > 0;
    if (!radius_tariffs_loaded)
    {
        Serial.println("No tariffs found for suppliers containing 'Radius'.");
        return false;
    }

    printRadiusTariffsSummary();
    return true;
}

static bool hasValidSystemTime()
{
    time_t now = time(nullptr);
    if (now <= 0)
    {
        return false;
    }

    struct tm timeinfo;
    localtime_r(&now, &timeinfo);
    return timeinfo.tm_year >= (2024 - 1900);
}

static void getDisplayTime(struct tm *timeinfo)
{
    memset(timeinfo, 0, sizeof(*timeinfo));

    if (hasValidSystemTime())
    {
        time_t now = time(nullptr);
        localtime_r(&now, timeinfo);
        return;
    }

    if (found_rtc)
    {
        rtc.getDateTime(timeinfo);
        return;
    }

    time_t fallback = 1712400000 + millis() / 1000;
    localtime_r(&fallback, timeinfo);
}

static const char *displayStationName(const char *station_id)
{
    if (station_id == nullptr || station_id[0] == '\0')
    {
        return "Ukendt";
    }

    if (strcmp(station_id, "FS") == 0)
    {
        return "Frederikssund";
    }
    if (strcmp(station_id, "KK") == 0)
    {
        return "Klampenborg";
    }

    return station_id;
}

static void extractDepartureTimeLabel(const char *date_time_text, char *time_label, size_t time_label_size)
{
    if (time_label == nullptr || time_label_size < 6)
    {
        return;
    }

    snprintf(time_label, time_label_size, "--:--");
    if (date_time_text == nullptr || strlen(date_time_text) < 16)
    {
        return;
    }

    time_label[0] = date_time_text[11];
    time_label[1] = date_time_text[12];
    time_label[2] = ':';
    time_label[3] = date_time_text[14];
    time_label[4] = date_time_text[15];
    time_label[5] = '\0';
}

static void buildTrainDestinationLabel(JsonObject train, char *destination, size_t destination_size)
{
    if (destination == nullptr || destination_size == 0)
    {
        return;
    }

    const char *station_id = nullptr;
    JsonArray target_station = train["TargetStation"].as<JsonArray>();
    if (!target_station.isNull() && !target_station[0].isNull())
    {
        station_id = target_station[0];
    }

    if (station_id == nullptr || station_id[0] == '\0')
    {
        JsonArray routes = train["Routes"].as<JsonArray>();
        if (!routes.isNull() && !routes[0].isNull())
        {
            station_id = routes[0]["DestinationStationId"] | "";
        }
    }

    snprintf(destination, destination_size, "%.10s", displayStationName(station_id));
}

static bool loadTrainDepartures(TrainDepartureRow *rows, int *row_count)
{
    if (rows == nullptr || row_count == nullptr)
    {
        return false;
    }

    *row_count = 0;

    if (WiFi.status() != WL_CONNECTED)
    {
        Serial.println("Skipping train departure download: WiFi not connected.");
        return false;
    }

    WebsocketsClient client;
    client.setCACert(MITTOG_ROOT_CA);
    String stationPath = String("/api/ws/stog/departure/") + LOCAL_TRAIN_STATION + "/";
    if (!client.connectSecure("api.mittog.dk", 443, stationPath.c_str()))
    {
        Serial.println("Train departures websocket connect failed.");
        return false;
    }

    WebsocketsMessage message = client.readBlocking();
    client.close();

    String payload = message.data();
    if (payload.length() == 0)
    {
        Serial.println("Train departures response was empty.");
        return false;
    }

    JsonDocument doc;
    DeserializationError error = deserializeJson(doc, payload);
    if (error)
    {
        Serial.printf("Train departures JSON parse failed: %s (payload bytes: %u)\n", error.c_str(), payload.length());
        return false;
    }

    JsonArray trains = doc["data"]["Trains"].as<JsonArray>();
    if (trains.isNull())
    {
        Serial.println("Train departures response did not contain trains.");
        return false;
    }

    for (JsonObject train : trains)
    {
        if ((train["IsCancelled"] | false))
        {
            continue;
        }
        if (*row_count >= MAX_TRAIN_DEPARTURES)
        {
            break;
        }

        TrainDepartureRow &row = rows[*row_count];
        memset(&row, 0, sizeof(row));

        const char *departure_time = train["EstimatedTimeDeparture"] | train["ScheduleTimeDeparture"] | "";
        extractDepartureTimeLabel(departure_time, row.time_label, sizeof(row.time_label));
        buildTrainDestinationLabel(train, row.destination, sizeof(row.destination));

        const char *track_text = train["TrackCurrent"] | "";
        if (track_text[0] == '\0')
        {
            track_text = train["TrackOriginal"] | "-";
        }
        snprintf(row.track, sizeof(row.track), "%s", track_text[0] == '\0' ? "-" : track_text);
        (*row_count)++;
    }

    if (*row_count == 0)
    {
        Serial.println("Train departures response did not contain active departures.");
        return false;
    }

    memcpy(cached_train_departures, rows, sizeof(cached_train_departures));
    cached_train_departure_count = *row_count;
    has_cached_train_departures = true;

    Serial.printf("Train departures loaded: %d\n", *row_count);
    return true;
}

static int buildCommuteMinutes()
{
    // return fixed mock value for testing without API calls
    // return 1;
    
    if (last_commute_api_call_ms != 0 && millis() - last_commute_api_call_ms < COMMUTE_API_MIN_INTERVAL_MS)
    {
        Serial.println("Skipping commute API call: minimum interval not elapsed.");
        return last_commute_api_minutes;
    }

    last_commute_api_call_ms = millis();
    int minutes = last_commute_api_minutes;
    HTTPClient http;
    http.begin("https://routes.googleapis.com/directions/v2:computeRoutes");
    http.addHeader("Content-Type", "application/json");
    http.addHeader("X-Goog-Api-Key", GOOGLE_MAPS_API_KEY);
    http.addHeader("X-Goog-FieldMask", "routes.duration");
    String requestBody = String("{ \"origin\":{ \"address\": \"") +
                         COMMUTE_FROM_ADDRESS +
                         "\" }, \"destination\":{ \"address\": \"" +
                         COMMUTE_TO_ADDRESS +
                         "\"}, \"routingPreference\": \"TRAFFIC_AWARE\", \"travelMode\": \"DRIVE\"}";
    int httpCode = http.POST(requestBody);
    if (httpCode != HTTP_CODE_OK)
    {
        Serial.println(String(httpCode));
    }
    else
    {
        String payload = http.getString();
        Serial.println(payload);
        JsonDocument doc;
        deserializeJson(doc, payload);
        Serial.println(doc["routes"][0]["duration"].as<String>());
        String dur = doc["routes"][0]["duration"].as<String>();
        if (dur.endsWith("s"))
        {
            minutes = dur.substring(0, dur.length() - 1).toInt() / 60;
        }
        else if (dur.endsWith("m"))
        {
            minutes = dur.substring(0, dur.length() - 1).toInt();
        }
    }

    http.end();
    last_commute_api_minutes = minutes;
    return minutes;
}

static uint16_t readBatteryVoltageMv()
{
    uint32_t raw_total = 0;
    for (uint8_t sample = 0; sample < BATTERY_SAMPLES; sample++)
    {
        raw_total += analogRead(BATT_PIN);
        delay(2);
    }

    uint32_t raw_average = raw_total / BATTERY_SAMPLES;
    uint32_t pin_voltage_mv = esp_adc_cal_raw_to_voltage(raw_average, &battery_adc_chars);
    uint32_t battery_voltage_mv = pin_voltage_mv * 2;
    if (battery_voltage_mv > 65535)
    {
        battery_voltage_mv = 65535;
    }

    return (uint16_t)battery_voltage_mv;
}

static uint8_t batteryPercentFromVoltageMv(uint16_t voltage_mv)
{
    if (voltage_mv <= 3300)
    {
        return 0;
    }
    if (voltage_mv >= 4200)
    {
        return 100;
    }

    if (voltage_mv <= 3600)
    {
        return (uint8_t)((voltage_mv - 3300) * 15 / 300);
    }
    if (voltage_mv <= 3700)
    {
        return (uint8_t)(15 + (voltage_mv - 3600) * 20 / 100);
    }
    if (voltage_mv <= 3800)
    {
        return (uint8_t)(35 + (voltage_mv - 3700) * 20 / 100);
    }
    if (voltage_mv <= 3900)
    {
        return (uint8_t)(55 + (voltage_mv - 3800) * 20 / 100);
    }
    if (voltage_mv <= 4100)
    {
        return (uint8_t)(75 + (voltage_mv - 3900) * 20 / 200);
    }

    return (uint8_t)(95 + (voltage_mv - 4100) * 5 / 100);
}

static int buildPowerRows(const struct tm &timeinfo, PowerPriceRow *rows)
{
    char requested_hour_key[14] = {0};
    strftime(requested_hour_key, sizeof(requested_hour_key), "%Y-%m-%dT%H", &timeinfo);

    if (has_cached_power_price_hour && strcmp(cached_power_price_hour_key, requested_hour_key) == 0)
    {
        memcpy(rows, cached_power_price_rows, sizeof(cached_power_price_rows));
        return cached_power_price_row_count;
    }

    struct tm start_time = timeinfo;
    start_time.tm_min = 0;
    start_time.tm_sec = 0;
    mktime(&start_time);

    struct tm end_time = timeinfo;
    end_time.tm_hour = 0;
    end_time.tm_min = 0;
    end_time.tm_sec = 0;
    end_time.tm_mday += 2;
    mktime(&end_time);

    char start_param[20];
    char end_param[20];
    strftime(start_param, sizeof(start_param), "%Y-%m-%dT%H:00", &start_time);
    strftime(end_param, sizeof(end_param), "%Y-%m-%dT%H:%M", &end_time);

    Serial.printf("Fetching day-ahead prices from %s to %s\n", start_param, end_param);

    String url = "https://api.energidataservice.dk/dataset/DayAheadPrices?filter=%7B%22PriceArea%22:[%22DK2%22]%7D&start=";
    url += start_param;
    url += "&end=";
    url += end_param;

    HTTPClient http;
    http.begin(url);
    http.setTimeout(20000);
    http.useHTTP10(true);
    int httpCode = http.GET();
    if (httpCode != HTTP_CODE_OK)
    {
        Serial.printf("Power prices request failed: %d\n", httpCode);
        http.end();
        memset(cached_power_price_rows, 0, sizeof(cached_power_price_rows));
        cached_power_price_row_count = 0;
        has_cached_power_price_hour = true;
        memcpy(cached_power_price_hour_key, requested_hour_key, sizeof(cached_power_price_hour_key));
        return 0;
    }

    JsonDocument filter;
    JsonObject record_filter = filter["records"].to<JsonArray>().add<JsonObject>();
    record_filter["TimeDK"] = true;
    record_filter["DayAheadPriceDKK"] = true;
    record_filter["DayAheadPriceEUR"] = true;

    WiFiClient *stream = http.getStreamPtr();
    stream->setTimeout(20000);
    String payload = stream->readString();
    http.end();

    if (payload.length() == 0)
    {
        Serial.println("Power prices response was empty.");
        memset(cached_power_price_rows, 0, sizeof(cached_power_price_rows));
        cached_power_price_row_count = 0;
        has_cached_power_price_hour = true;
        memcpy(cached_power_price_hour_key, requested_hour_key, sizeof(cached_power_price_hour_key));
        return 0;
    }

    JsonDocument doc;
    DeserializationError error = deserializeJson(doc, payload, DeserializationOption::Filter(filter));
    if (error)
    {
        Serial.printf("Power prices JSON parse failed: %s (payload bytes: %u)\n", error.c_str(), payload.length());
        memset(cached_power_price_rows, 0, sizeof(cached_power_price_rows));
        cached_power_price_row_count = 0;
        has_cached_power_price_hour = true;
        memcpy(cached_power_price_hour_key, requested_hour_key, sizeof(cached_power_price_hour_key));
        return 0;
    }

    Serial.printf("Power prices payload bytes: %u\n", payload.length());

    JsonArray records = doc["records"].as<JsonArray>();
    if (records.isNull())
    {
        Serial.println("Power prices response did not contain records.");
        memset(cached_power_price_rows, 0, sizeof(cached_power_price_rows));
        cached_power_price_row_count = 0;
        has_cached_power_price_hour = true;
        memcpy(cached_power_price_hour_key, requested_hour_key, sizeof(cached_power_price_hour_key));
        return 0;
    }

    int record_count = 0;
    for (JsonVariant r : records) record_count++;
    Serial.printf("Day-ahead prices: received %d records\n", record_count);

    char current_hour_key[14] = {0};
    float hour_sum = 0.0f;
    int hour_samples = 0;
    int row_count = 0;

    for (JsonObject record : records)
    {
        const char *time_dk = record["TimeDK"] | "";
        if (strlen(time_dk) < 13)
        {
            continue;
        }

        char hour_key[14];
        memcpy(hour_key, time_dk, 13);
        hour_key[13] = '\0';

        if (current_hour_key[0] != '\0' && strcmp(current_hour_key, hour_key) != 0)
        {
            if (row_count >= MAX_TABLE_ROWS)
            {
                break;
            }

            snprintf(rows[row_count].hour_label, sizeof(rows[row_count].hour_label), "%c%c:00", current_hour_key[11], current_hour_key[12]);
            float day_ahead_avg = hour_sum / hour_samples;
            float radius_tariff = buildRadiusTariffForDateTime(current_hour_key);
            rows[row_count].price = day_ahead_avg + radius_tariff + FIXED_PRICE_PER_HOUR;
            Serial.printf("Hour %s: day_ahead=%.4f, radius=%.4f, fixed=%.4f -> total=%.4f\n",
                          rows[row_count].hour_label, day_ahead_avg, radius_tariff, FIXED_PRICE_PER_HOUR, rows[row_count].price);
            row_count++;
            hour_sum = 0.0f;
            hour_samples = 0;
        }

        if (current_hour_key[0] == '\0' || strcmp(current_hour_key, hour_key) != 0)
        {
            memcpy(current_hour_key, hour_key, sizeof(current_hour_key));
        }

        float raw_day_ahead;
        if (record["DayAheadPriceDKK"].isNull()) {
            float raw_eur = record["DayAheadPriceEUR"] | 0.0f;
            raw_day_ahead = raw_eur * EUR_TO_DKK;
            Serial.printf("  [%s] DayAheadPriceEUR=%.2f -> DKK=%.2f\n", time_dk, raw_eur, raw_day_ahead);
        } else {
            raw_day_ahead = record["DayAheadPriceDKK"] | 0.0f;
            Serial.printf("  [%s] DayAheadPriceDKK=%.2f\n", time_dk, raw_day_ahead);
        }
        float day_ahead_price = raw_day_ahead / 1000 * 1.25f;
        hour_sum += day_ahead_price;
        hour_samples++;
    }

    if (hour_samples > 0 && row_count < MAX_TABLE_ROWS)
    {
        snprintf(rows[row_count].hour_label, sizeof(rows[row_count].hour_label), "%c%c:00", current_hour_key[11], current_hour_key[12]);
        float day_ahead_avg = hour_sum / hour_samples;
        float radius_tariff = buildRadiusTariffForDateTime(current_hour_key);
        rows[row_count].price = day_ahead_avg + radius_tariff + FIXED_PRICE_PER_HOUR;
        Serial.printf("Hour %s: day_ahead=%.4f, radius=%.4f, fixed=%.4f -> total=%.4f\n",
                      rows[row_count].hour_label, day_ahead_avg, radius_tariff, FIXED_PRICE_PER_HOUR, rows[row_count].price);
        row_count++;
    }

    for (int left = 0, right = row_count - 1; left < right; left++, right--)
    {
        PowerPriceRow temp = rows[left];
        rows[left] = rows[right];
        rows[right] = temp;
    }

    memcpy(cached_power_price_rows, rows, sizeof(cached_power_price_rows));
    cached_power_price_row_count = row_count;
    has_cached_power_price_hour = true;
    memcpy(cached_power_price_hour_key, requested_hour_key, sizeof(cached_power_price_hour_key));

    return row_count;
}

static void printPowerRowsTable(const char *label, const PowerPriceRow *rows, int row_count)
{
    Serial.printf("%s (%d rows)\n", label, row_count);
    Serial.println("Hour   Avg DKK");
    Serial.println("-------------");
    for (int index = 0; index < row_count; index++)
    {
        Serial.printf("%-5s  %7.3f\n", rows[index].hour_label, rows[index].price);
    }
}

static void buildDashboardState(DashboardState *state)
{
    struct tm timeinfo;
    getDisplayTime(&timeinfo);

    strftime(state->time_text, sizeof(state->time_text), "%H:%M", &timeinfo);
    strftime(state->date_text, sizeof(state->date_text), "%Y-%m-%d", &timeinfo);
    snprintf(state->commute_minutes, sizeof(state->commute_minutes), "%d", buildCommuteMinutes());
    state->battery_voltage_mv = readBatteryVoltageMv();
    state->battery_percent = batteryPercentFromVoltageMv(state->battery_voltage_mv);
    state->row_count = buildPowerRows(timeinfo, state->rows);
    state->train_departure_count = 0;

    if (state->row_count <= 0)
    {
        if (has_last_dashboard_state && last_dashboard_state.row_count > 0)
        {
            state->row_count = last_dashboard_state.row_count;
            memcpy(state->rows, last_dashboard_state.rows, sizeof(state->rows));
            printPowerRowsTable("Power price table (cached)", state->rows, state->row_count);
        }
        else
        {
            memset(state->rows, 0, sizeof(state->rows));
            state->row_count = 0;
            Serial.println("Power price table unavailable.");
        }
    }
    else
    {
        printPowerRowsTable("Power price table (API)", state->rows, state->row_count);
    }

    if (!loadTrainDepartures(state->train_departures, &state->train_departure_count))
    {
        if (has_last_dashboard_state && last_dashboard_state.train_departure_count > 0)
        {
            state->train_departure_count = last_dashboard_state.train_departure_count;
            memcpy(state->train_departures, last_dashboard_state.train_departures, sizeof(state->train_departures));
            Serial.println("Train departures unavailable, using last dashboard state.");
        }
        else if (has_cached_train_departures && cached_train_departure_count > 0)
        {
            state->train_departure_count = cached_train_departure_count;
            memcpy(state->train_departures, cached_train_departures, sizeof(state->train_departures));
            Serial.println("Train departures unavailable, using cached train state.");
        }
        else
        {
            memset(state->train_departures, 0, sizeof(state->train_departures));
            Serial.println("Train departures unavailable.");
        }
    }
}

static bool hasUpdateCardChanged(const DashboardState &current, const DashboardState &previous)
{
    return strcmp(current.time_text, previous.time_text) != 0 ||
           strcmp(current.date_text, previous.date_text) != 0;
}

static bool hasCommuteCardChanged(const DashboardState &current, const DashboardState &previous)
{
    return strcmp(current.commute_minutes, previous.commute_minutes) != 0;
}

static bool hasBatteryChanged(const DashboardState &current, const DashboardState &previous)
{
    return current.battery_percent != previous.battery_percent;
}

static bool hasPriceTableChanged(const DashboardState &current, const DashboardState &previous)
{
    if (current.row_count != previous.row_count)
    {
        return true;
    }

    for (int index = 0; index < current.row_count; index++)
    {
        if (strcmp(current.rows[index].hour_label, previous.rows[index].hour_label) != 0)
        {
            return true;
        }
        if (current.rows[index].price != previous.rows[index].price)
        {
            return true;
        }
    }
    return false;
}

static bool hasTrainCardChanged(const DashboardState &current, const DashboardState &previous)
{
    if (current.train_departure_count != previous.train_departure_count)
    {
        return true;
    }

    for (int index = 0; index < current.train_departure_count; index++)
    {
        if (strcmp(current.train_departures[index].time_label, previous.train_departures[index].time_label) != 0)
        {
            return true;
        }
        if (strcmp(current.train_departures[index].destination, previous.train_departures[index].destination) != 0)
        {
            return true;
        }
        if (strcmp(current.train_departures[index].track, previous.train_departures[index].track) != 0)
        {
            return true;
        }
    }

    return false;
}

static uint16_t nextTinyCodePoint(const char **text)
{
    const uint8_t *ptr = (const uint8_t *)*text;
    if (*ptr == 0)
    {
        return 0;
    }

    if ((*ptr & 0x80) == 0)
    {
        (*text)++;
        return *ptr;
    }

    if ((*ptr & 0xE0) == 0xC0 && ptr[1] != 0)
    {
        uint16_t codepoint = ((ptr[0] & 0x1F) << 6) | (ptr[1] & 0x3F);
        *text += 2;
        return codepoint;
    }

    if ((*ptr & 0xF0) == 0xE0 && ptr[1] != 0 && ptr[2] != 0)
    {
        uint16_t codepoint = ((ptr[0] & 0x0F) << 12) |
                             ((ptr[1] & 0x3F) << 6) |
                             (ptr[2] & 0x3F);
        *text += 3;
        return codepoint;
    }

    (*text)++;
    return '?';
}

static const uint8_t *tinyGlyph(uint16_t ch)
{
    static const uint8_t blank[7] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    static const uint8_t dash[7] = {0x00, 0x00, 0x00, 0x1F, 0x00, 0x00, 0x00};
    static const uint8_t dot[7] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x0C, 0x0C};
    static const uint8_t colon[7] = {0x00, 0x0C, 0x0C, 0x00, 0x0C, 0x0C, 0x00};
    static const uint8_t b[7] = {0x1E, 0x11, 0x11, 0x1E, 0x11, 0x11, 0x1E};
    static const uint8_t n0[7] = {0x0E, 0x11, 0x13, 0x15, 0x19, 0x11, 0x0E};
    static const uint8_t n1[7] = {0x04, 0x0C, 0x14, 0x04, 0x04, 0x04, 0x1F};
    static const uint8_t n2[7] = {0x0E, 0x11, 0x01, 0x02, 0x04, 0x08, 0x1F};
    static const uint8_t n3[7] = {0x1E, 0x01, 0x01, 0x0E, 0x01, 0x01, 0x1E};
    static const uint8_t n4[7] = {0x02, 0x06, 0x0A, 0x12, 0x1F, 0x02, 0x02};
    static const uint8_t n5[7] = {0x1F, 0x10, 0x10, 0x1E, 0x01, 0x01, 0x1E};
    static const uint8_t n6[7] = {0x06, 0x08, 0x10, 0x1E, 0x11, 0x11, 0x0E};
    static const uint8_t n7[7] = {0x1F, 0x01, 0x02, 0x04, 0x08, 0x08, 0x08};
    static const uint8_t n8[7] = {0x0E, 0x11, 0x11, 0x0E, 0x11, 0x11, 0x0E};
    static const uint8_t n9[7] = {0x0E, 0x11, 0x11, 0x0F, 0x01, 0x02, 0x1C};
    static const uint8_t a[7] = {0x0E, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11};
    static const uint8_t c[7] = {0x0E, 0x11, 0x10, 0x10, 0x10, 0x11, 0x0E};
    static const uint8_t d[7] = {0x1E, 0x11, 0x11, 0x11, 0x11, 0x11, 0x1E};
    static const uint8_t e[7] = {0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x1F};
    static const uint8_t f[7] = {0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x10};
    static const uint8_t g[7] = {0x0E, 0x11, 0x10, 0x17, 0x11, 0x11, 0x0E};
    static const uint8_t i[7] = {0x1F, 0x04, 0x04, 0x04, 0x04, 0x04, 0x1F};
    static const uint8_t j[7] = {0x07, 0x02, 0x02, 0x02, 0x12, 0x12, 0x0C};
    static const uint8_t k[7] = {0x11, 0x12, 0x14, 0x18, 0x14, 0x12, 0x11};
    static const uint8_t l[7] = {0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x1F};
    static const uint8_t m[7] = {0x11, 0x1B, 0x15, 0x15, 0x11, 0x11, 0x11};
    static const uint8_t n[7] = {0x11, 0x19, 0x15, 0x13, 0x11, 0x11, 0x11};
    static const uint8_t o[7] = {0x0E, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E};
    static const uint8_t p[7] = {0x1E, 0x11, 0x11, 0x1E, 0x10, 0x10, 0x10};
    static const uint8_t r[7] = {0x1E, 0x11, 0x11, 0x1E, 0x14, 0x12, 0x11};
    static const uint8_t s[7] = {0x0F, 0x10, 0x10, 0x0E, 0x01, 0x01, 0x1E};
    static const uint8_t t[7] = {0x1F, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04};
    static const uint8_t u[7] = {0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E};
    static const uint8_t w[7] = {0x11, 0x11, 0x11, 0x15, 0x15, 0x15, 0x0A};
    static const uint8_t ae_lower[7] = {0x0E, 0x11, 0x1D, 0x15, 0x1D, 0x10, 0x0F};
    static const uint8_t oe_lower[7] = {0x0E, 0x11, 0x15, 0x15, 0x15, 0x11, 0x0E};
    static const uint8_t aa_lower[7] = {0x04, 0x0A, 0x0E, 0x01, 0x0F, 0x11, 0x0F};
    static const uint8_t ae_upper[7] = {0x0A, 0x11, 0x1F, 0x15, 0x1F, 0x11, 0x11};
    static const uint8_t oe_upper[7] = {0x0E, 0x11, 0x15, 0x15, 0x15, 0x11, 0x0E};
    static const uint8_t aa_upper[7] = {0x0A, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11};

    switch (ch)
    {
    case '0': return n0;
    case '1': return n1;
    case '2': return n2;
    case '3': return n3;
    case '4': return n4;
    case '5': return n5;
    case '6': return n6;
    case '7': return n7;
    case '8': return n8;
    case '9': return n9;
    case 'A':
    case 'a': return a;
    case 'B':
    case 'b': return b;
    case 'C':
    case 'c': return c;
    case 'D':
    case 'd': return d;
    case 'E':
    case 'e': return e;
    case 'F':
    case 'f': return f;
    case 'G':
    case 'g': return g;
    case 'I':
    case 'i': return i;
    case 'J':
    case 'j': return j;
    case 'K':
    case 'k': return k;
    case 'L':
    case 'l': return l;
    case 'M':
    case 'm': return m;
    case 'N':
    case 'n': return n;
    case 'O':
    case 'o': return o;
    case 'P':
    case 'p': return p;
    case 'R':
    case 'r': return r;
    case 'S':
    case 's': return s;
    case 'T':
    case 't': return t;
    case 'U':
    case 'u': return u;
    case 'W':
    case 'w': return w;
    case 0x00E6: return ae_lower;
    case 0x00F8: return oe_lower;
    case 0x00E5: return aa_lower;
    case 0x00C6: return ae_upper;
    case 0x00D8: return oe_upper;
    case 0x00C5: return aa_upper;
    case '-': return dash;
    case '.': return dot;
    case ':': return colon;
    case ' ': return blank;
    default: return blank;
    }
}

static void drawTinyChar(int32_t x, int32_t y, uint16_t ch, int32_t scale, uint8_t color)
{
    const uint8_t *glyph = tinyGlyph(ch);
    for (int32_t row = 0; row < 7; row++)
    {
        for (int32_t col = 0; col < 5; col++)
        {
            if ((glyph[row] & (1 << (4 - col))) == 0)
            {
                continue;
            }
            epd_fill_rect(x + col * scale, y + row * scale, scale, scale, color, framebuffer);
        }
    }
}

static int32_t tinyTextWidth(const char *text, int32_t scale)
{
    int32_t width = 0;
    const char *cursor = text;
    while (*cursor)
    {
        nextTinyCodePoint(&cursor);
        width += 6 * scale;
    }
    return width > 0 ? width - scale : 0;
}

static void drawTinyText(int32_t x, int32_t y, const char *text, int32_t scale, uint8_t color)
{
    const char *cursor = text;
    while (*cursor)
    {
        uint16_t codepoint = nextTinyCodePoint(&cursor);
        drawTinyChar(x, y, codepoint, scale, color);
        x += 6 * scale;
    }
}

static void drawTinyCentered(const Rect_t &area, int32_t y, const char *text, int32_t scale, uint8_t color)
{
    drawTinyText(area.x + (area.width - tinyTextWidth(text, scale)) / 2, y, text, scale, color);
}

static void drawPanel(const Rect_t &area)
{
    epd_fill_rect(area.x, area.y, area.width, area.height, COLOR_PANEL, framebuffer);
    epd_draw_rect(area.x, area.y, area.width, area.height, COLOR_TEXT, framebuffer);
}

static void drawFiraCentered(const Rect_t &area, int32_t baseline_y, const char *text)
{
    int32_t probe_x = 0;
    int32_t probe_y = FiraSans.ascender;
    int32_t x1 = 0;
    int32_t y1 = 0;
    int32_t width = 0;
    int32_t height = 0;
    get_text_bounds((GFXfont *)&FiraSans, text, &probe_x, &probe_y, &x1, &y1, &width, &height, NULL);

    int32_t cursor_x = area.x + (area.width - width) / 2 - x1;
    int32_t cursor_y = baseline_y;
    writeln((GFXfont *)&FiraSans, text, &cursor_x, &cursor_y, framebuffer);
}

static const char *commuteMoodEmoji(int commute_minutes)
{
    if (commute_minutes >= 0 && commute_minutes < 60)
    {
        return "\xF0\x9F\x99\x82";
    }

    if (commute_minutes > 75)
    {
        return "\xF0\x9F\x98\xA0";
    }

    return nullptr;
}

static void drawFiraText(int32_t x, int32_t baseline_y, const char *text)
{
    int32_t cursor_x = x;
    int32_t cursor_y = baseline_y;
    writeln((GFXfont *)&FiraSans, text, &cursor_x, &cursor_y, framebuffer);
}

static void measureFiraText(const char *text, int32_t *x1, int32_t *width)
{
    int32_t probe_x = 0;
    int32_t probe_y = FiraSans.ascender;
    int32_t y1 = 0;
    int32_t height = 0;
    get_text_bounds((GFXfont *)&FiraSans, text, &probe_x, &probe_y, x1, &y1, width, &height, NULL);
}

static void drawCommuteCard(const DashboardState &state)
{
    drawPanel(COMMUTE_CARD_AREA);
    drawTinyText(COMMUTE_CARD_AREA.x + 18, COMMUTE_CARD_AREA.y + 18, "Tid til arbejde", 2, COLOR_TEXT);

    const char *emoji = commuteMoodEmoji(atoi(state.commute_minutes));
    const int32_t baseline_y = COMMUTE_CARD_AREA.y + 92;

    if (emoji == nullptr)
    {
        drawFiraCentered(COMMUTE_CARD_AREA, baseline_y, state.commute_minutes);
    }
    else
    {
        int32_t minutes_x1 = 0;
        int32_t minutes_width = 0;
        int32_t emoji_x1 = 0;
        int32_t emoji_width = 0;
        const int32_t gap = 12;

        measureFiraText(state.commute_minutes, &minutes_x1, &minutes_width);
        measureFiraText(emoji, &emoji_x1, &emoji_width);

        int32_t content_x = COMMUTE_CARD_AREA.x + (COMMUTE_CARD_AREA.width - (minutes_width + gap + emoji_width)) / 2;
        drawFiraText(content_x - minutes_x1, baseline_y, state.commute_minutes);
        drawFiraText(content_x + minutes_width + gap - emoji_x1, baseline_y, emoji);
    }

    drawTinyCentered(COMMUTE_CARD_AREA, COMMUTE_CARD_AREA.y + 102, "MIN", 2, COLOR_TEXT);
}

static void drawBatteryIndicator(const DashboardState &state)
{
    char percent_text[8];
    snprintf(percent_text, sizeof(percent_text), "%u%%", state.battery_percent);

    const int32_t scale = 2;
    const int32_t icon_width = 24;
    const int32_t icon_height = 12;
    const int32_t terminal_width = 3;
    const int32_t terminal_height = 6;
    const int32_t text_gap = 8;

    int32_t percent_width = tinyTextWidth(percent_text, scale);
    int32_t icon_x = BATTERY_AREA.x + BATTERY_AREA.width - icon_width - terminal_width;
    int32_t icon_y = BATTERY_AREA.y + (BATTERY_AREA.height - icon_height) / 2;
    int32_t text_x = icon_x - text_gap - percent_width;
    int32_t text_y = BATTERY_AREA.y + (BATTERY_AREA.height - 7 * scale) / 2;

    drawTinyText(text_x, text_y, percent_text, scale, COLOR_TEXT);

    epd_draw_rect(icon_x, icon_y, icon_width, icon_height, COLOR_TEXT, framebuffer);
    epd_fill_rect(icon_x + icon_width, icon_y + (icon_height - terminal_height) / 2, terminal_width, terminal_height, COLOR_TEXT, framebuffer);

    int32_t fill_width = (icon_width - 4) * state.battery_percent / 100;
    if (state.battery_percent > 0 && fill_width < 2)
    {
        fill_width = 2;
    }
    if (fill_width > 0)
    {
        epd_fill_rect(icon_x + 2, icon_y + 2, fill_width, icon_height - 4, COLOR_TEXT, framebuffer);
    }
}

static void drawPriceTable(const Rect_t &table_area, const PowerPriceRow *rows, int row_count)
{
    drawPanel(table_area);
    const int32_t inner_x = table_area.x + 10;
    const int32_t inner_y = table_area.y + 10;
    const int32_t inner_width = table_area.width - 20;
    const int32_t inner_height = table_area.height - 20;
    const int32_t column_gap = 10;
    const int32_t column_width = (inner_width - column_gap * (PRICE_TABLE_COLUMNS - 1)) / PRICE_TABLE_COLUMNS;
    const int32_t row_height = inner_height / MAX_ROWS_PER_COLUMN;

    float max_price = 0.0f;
    for (int index = 0; index < row_count; index++)
    {
        if (rows[index].price > max_price)
        {
            max_price = rows[index].price;
        }
    }

    for (int column = 0; column < PRICE_TABLE_COLUMNS; column++)
    {
        int32_t column_x = inner_x + column * (column_width + column_gap);
        Rect_t column_area = {
            .x = column_x,
            .y = inner_y,
            .width = column_width,
            .height = inner_height,
        };
        epd_draw_rect(column_area.x, column_area.y, column_area.width, column_area.height, COLOR_TEXT, framebuffer);

        for (int row = 0; row < MAX_ROWS_PER_COLUMN; row++)
        {
            int index = column * MAX_ROWS_PER_COLUMN + row;
            int32_t row_y = column_area.y + row * row_height;
            epd_draw_hline(column_area.x + 1, row_y + row_height - 1, column_area.width - 2, COLOR_GRID, framebuffer);

            if (column >= ACTIVE_PRICE_TABLE_COLUMNS || index >= row_count)
            {
                continue;
            }

            drawTinyText(column_area.x + 8, row_y + 6, rows[index].hour_label, 2, COLOR_TEXT);

            char price_text[8];
            snprintf(price_text, sizeof(price_text), "%.2f", rows[index].price);
            drawTinyText(column_area.x + 84, row_y + 6, price_text, 2, COLOR_TEXT);

            int32_t bar_x = column_area.x + 150;
            int32_t bar_width = column_area.width - 162;
            int32_t bar_y = row_y + 8;
            int32_t bar_height = row_height - 10;
            epd_fill_rect(bar_x, bar_y, bar_width, bar_height, COLOR_BAR_BG, framebuffer);

            int32_t fill_width = (int32_t)((rows[index].price / max_price) * bar_width);
            if (fill_width < 8)
            {
                fill_width = 8;
            }
            if (fill_width > bar_width)
            {
                fill_width = bar_width;
            }
            epd_fill_rect(bar_x, bar_y, fill_width, bar_height, COLOR_BAR_FG, framebuffer);
        }
    }
}

static void drawTrainCard(const Rect_t &card_area, const TrainDepartureRow *rows, int row_count)
{
    drawPanel(card_area);

    const int32_t left_padding = 16;
    const int32_t header_y = card_area.y + 18;
    const int32_t table_top = card_area.y + 52;
    const int32_t content_left = card_area.x + left_padding;
    const int32_t destination_x = card_area.x + 104;
    const int32_t track_x = card_area.x + card_area.width - 42;
    const int32_t row_height = (card_area.height - 74) / MAX_TRAIN_DEPARTURES;

    drawTinyText(content_left, header_y, "Naeste tog", 2, COLOR_TEXT);
    drawTinyText(content_left, table_top - 12, "Tid", 1, COLOR_TEXT);
    drawTinyText(destination_x, table_top - 12, "Destination", 1, COLOR_TEXT);
    drawTinyText(track_x, table_top - 12, "Spor", 1, COLOR_TEXT);
    epd_draw_hline(card_area.x + 10, table_top, card_area.width - 20, COLOR_GRID, framebuffer);

    if (row_count <= 0)
    {
        drawTinyCentered(card_area, card_area.y + card_area.height / 2 - 7, "Ingen data", 2, COLOR_TEXT);
        return;
    }

    for (int index = 0; index < MAX_TRAIN_DEPARTURES; index++)
    {
        int32_t row_y = table_top + 10 + index * row_height;
        if (index < row_count)
        {
            drawTinyText(content_left, row_y, rows[index].time_label, 2, COLOR_TEXT);
            drawTinyText(destination_x, row_y, rows[index].destination, 2, COLOR_TEXT);
            drawTinyText(track_x, row_y, rows[index].track, 2, COLOR_TEXT);
        }

        if (index + 1 < MAX_TRAIN_DEPARTURES)
        {
            epd_draw_hline(card_area.x + 10, row_y + row_height - 8, card_area.width - 20, COLOR_GRID, framebuffer);
        }
    }
}

static void renderDashboard(const DashboardState &state)
{
    memset(framebuffer, 0xFF, EPD_WIDTH * EPD_HEIGHT / 2);

    drawPanel(UPDATE_CARD_AREA);

    drawTinyText(UPDATE_CARD_AREA.x + 18, UPDATE_CARD_AREA.y + 18, "Sidst opdateret", 2, COLOR_TEXT);
    drawFiraCentered(UPDATE_CARD_AREA, UPDATE_CARD_AREA.y + 92, state.time_text);
    drawTinyCentered(UPDATE_CARD_AREA, UPDATE_CARD_AREA.y + 102, state.date_text, 2, COLOR_TEXT);

    drawCommuteCard(state);

    drawBatteryIndicator(state);
    drawPriceTable(PRICE_TABLE_AREA, state.rows, state.row_count);
    drawTrainCard(TRAIN_CARD_AREA, state.train_departures, state.train_departure_count);
}

void WiFiGotIP(WiFiEvent_t event, WiFiEventInfo_t info)
{
    Serial.println("WiFi connected");
    Serial.println("IP address: ");
    Serial.println(IPAddress(info.got_ip.ip_info.ip.addr));
}

void timeavailable(struct timeval *t)
{
    Serial.println("[WiFi]: Got time adjustment from NTP!");
    rtc.hwClockWrite();
}

void setup()
{
    Serial.begin(115200);
    btStop();

    // Set WiFi to station mode and disconnect from an AP if it was previously connected
    WiFi.mode(WIFI_STA);
    WiFi.disconnect();
    WiFi.onEvent(WiFiGotIP, WiFiEvent_t::ARDUINO_EVENT_WIFI_STA_GOT_IP);

    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

    // set notification call-back function
    sntp_set_time_sync_notification_cb(timeavailable);

    configTzTime(time_zone, ntpServer1, ntpServer2);

    // Correct the ADC reference voltage
    analogReadResolution(12);
    analogSetPinAttenuation(BATT_PIN, ADC_11db);
    esp_adc_cal_characteristics_t adc_chars;
    esp_adc_cal_value_t val_type = esp_adc_cal_characterize(
        ADC_UNIT_2,
        ADC_ATTEN_DB_11,
        ADC_WIDTH_BIT_12,
        1100,
        &adc_chars);

    if (val_type == ESP_ADC_CAL_VAL_EFUSE_VREF)
    {
        Serial.printf("eFuse Vref: %umV\r\n", adc_chars.vref);
        vref = adc_chars.vref;
    }
    battery_adc_chars = adc_chars;

    framebuffer = (uint8_t *)ps_calloc(sizeof(uint8_t), EPD_WIDTH * EPD_HEIGHT / 2);
    if (!framebuffer)
    {
        Serial.println("alloc memory failed !!!");
        while (1)
            ;
    }
    memset(framebuffer, 0xFF, EPD_WIDTH * EPD_HEIGHT / 2);

    epd_init();
    epd_poweron();
    epd_clear();
#if defined(CONFIG_IDF_TARGET_ESP32S3)
    // Assuming that the previous touch was in sleep state, wake it up
    pinMode(TOUCH_INT, OUTPUT);
    digitalWrite(TOUCH_INT, HIGH);

    Wire.begin(BOARD_SDA, BOARD_SCL);

    rtc.begin(Wire);

    Wire.beginTransmission(0x51);
    found_rtc = Wire.endTransmission() == 0;

    /*
     * The touch reset pin uses hardware pull-up,
     * and the function of setting the I2C device address cannot be used.
     * Use scanning to obtain the touch device address.*/
    uint8_t touchAddress = 0x14;

    Wire.beginTransmission(0x14);
    if (Wire.endTransmission() == 0)
    {
        touchAddress = 0x14;
    }
    Wire.beginTransmission(0x5D);
    if (Wire.endTransmission() == 0)
    {
        touchAddress = 0x5D;
    }
#endif

    if (waitForWiFiConnection(WIFI_CONNECT_TIMEOUT_MS))
    {
        loadRadiusTariffs();
    }
    else
    {
        Serial.println("WiFi did not connect before tariff download timeout.");
    }

    DashboardState current_state;
    buildDashboardState(&current_state);
    renderDashboard(current_state);
    epd_draw_image(epd_full_screen(), framebuffer, BLACK_ON_WHITE);
    last_dashboard_state = current_state;
    has_last_dashboard_state = true;
    last_update_ms = millis();
    partial_update_count = 1;
    force_full_refresh = false;

    epd_poweroff_all();

    setCpuFrequencyMhz(80);

    // Enable wake-up by timer
    esp_err_t result = esp_sleep_enable_timer_wakeup(LOOPDELAY_S * 1000ULL);

    if (result == ESP_OK) {
        Serial.println("Timer Wake-Up set successfully as wake-up source.");
    } else {
        Serial.println("Failed to set Timer Wake-Up as wake-up source.");
    }
}

void loop()
{
    Serial.println("Loop start");
    if (last_update_ms == 0 || millis() - last_update_ms >= UPDATE_INTERVAL_MS)
    {
        Serial.println("Updating dashboard...");
        last_update_ms = millis();
        epd_poweron();

        DashboardState current_state;
        buildDashboardState(&current_state);

        bool update_card_changed = !has_last_dashboard_state || hasUpdateCardChanged(current_state, last_dashboard_state);
        bool commute_card_changed = !has_last_dashboard_state || hasCommuteCardChanged(current_state, last_dashboard_state);
        bool battery_changed = !has_last_dashboard_state || hasBatteryChanged(current_state, last_dashboard_state);
        bool price_table_changed = !has_last_dashboard_state || hasPriceTableChanged(current_state, last_dashboard_state);
        bool train_card_changed = !has_last_dashboard_state || hasTrainCardChanged(current_state, last_dashboard_state);
        bool full_refresh = force_full_refresh || partial_update_count >= FULL_REFRESH_EVERY_UPDATES;
        
        if (full_refresh)
        {
            epd_clear();
            partial_update_count = 0;
            force_full_refresh = false;
        }
        else
        {
            if (!update_card_changed && !commute_card_changed && !battery_changed && !price_table_changed && !train_card_changed)
            {
                epd_poweroff_all();
                delay(2);
                return;
            }

            if (update_card_changed)
            {
                epd_clear_area(UPDATE_CARD_AREA);
            }
            if (commute_card_changed)
            {
                epd_clear_area(COMMUTE_CARD_AREA);
            }
            if (battery_changed)
            {
                epd_clear_area(BATTERY_AREA);
            }
            if (price_table_changed)
            {
                epd_clear_area(PRICE_TABLE_AREA);
            }
            if (train_card_changed)
            {
                epd_clear_area(TRAIN_CARD_AREA);
            }
        }

        renderDashboard(current_state);
        epd_draw_image(epd_full_screen(), framebuffer, BLACK_ON_WHITE);
        last_dashboard_state = current_state;
        has_last_dashboard_state = true;
        partial_update_count++;

        epd_poweroff_all();
    }

    delay(LOOPDELAY_S);
}
