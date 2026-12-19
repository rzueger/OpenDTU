// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * PvPush: push inverter live data via HTTPS POST (see include/PvPush.h).
 */
#include "PvPush.h"
#include "Configuration.h"
#include "NetworkSettings.h"
#include "PvPushCerts.h"
#include "__compiled_constants.h"
#include <ArduinoJson.h>
#include <HTTPClient.h>
#include <Hoymiles.h>
#include <LittleFS.h>
#include <WiFiClientSecure.h>
#include <cmath>

#undef TAG
static const char* TAG = "pvpush";

#define PVPUSH_CONFIG_FILE "/pvpush.json"
#define PVPUSH_INTERVAL_DEFAULT 300
#define PVPUSH_INTERVAL_MIN 60
#define PVPUSH_INTERVAL_MAX 3600
#define PVPUSH_DISABLED_RECHECK_S 60 // re-check config file this often while disabled
#define PVPUSH_FIRST_RUN_DELAY_S 60 // give network and first inverter poll time after boot
#define PVPUSH_TIMEOUT_MS 10000
#define PVPUSH_RADIO_WAIT_MAX_MS 30000 // max wait for idle radio before skipping a cycle
#define PVPUSH_MIN_FREE_HEAP 40000 // TLS needs roughly this much

PvPushClass PvPush;

PvPushClass::PvPushClass()
    : _loopTask(PVPUSH_DISABLED_RECHECK_S * TASK_SECOND, TASK_FOREVER, std::bind(&PvPushClass::loop, this))
{
}

void PvPushClass::init(Scheduler& scheduler)
{
    applyLogLevel();
    readConfig();

    scheduler.addTask(_loopTask);
    _loopTask.enableDelayed(PVPUSH_FIRST_RUN_DELAY_S * TASK_SECOND);
}

void PvPushClass::applyLogLevel()
{
    // Log at INFO even if the global default level is lower. pvpush is not a
    // UI-configurable module, so this overrides no user setting. Re-applied each
    // cycle because saving the log settings in the UI resets all tag levels.
    esp_log_level_set(TAG, ESP_LOG_INFO);
}

void PvPushClass::readConfig()
{
    String state;
    _enabled = false;
    _url = "";
    _key = "";
    _intervalS = PVPUSH_INTERVAL_DEFAULT;

    File f = LittleFS.open(PVPUSH_CONFIG_FILE, "r");
    if (!f) {
        state = "disabled: " PVPUSH_CONFIG_FILE " not found";
    } else {
        JsonDocument doc;
        const DeserializationError err = deserializeJson(doc, f);
        f.close();
        if (err) {
            state = String("disabled: " PVPUSH_CONFIG_FILE " invalid JSON (") + err.c_str() + ")";
        } else {
            _url = doc["url"] | "";
            _key = doc["key"] | "";
            int32_t interval = doc["interval"] | PVPUSH_INTERVAL_DEFAULT;
            _intervalS = std::max<int32_t>(PVPUSH_INTERVAL_MIN, std::min<int32_t>(PVPUSH_INTERVAL_MAX, interval));

            if (_url.isEmpty() || _key.isEmpty()) {
                state = "disabled: url or key empty in " PVPUSH_CONFIG_FILE;
            } else if (!_url.startsWith("https://")) {
                state = "disabled: url must start with https://";
            } else {
                _enabled = true;
                // Never log the key
                state = "enabled: url=" + _url + " interval=" + String(_intervalS) + "s";
            }
        }
    }

    if (!_enabled) {
        _url = "";
        _key = "";
    }

    if (state != _lastConfigState) {
        _lastConfigState = state;
        ESP_LOG_LEVEL_LOCAL((_enabled ? ESP_LOG_INFO : ESP_LOG_WARN), TAG, "%s", state.c_str());
    }
}

void PvPushClass::loop()
{
    if (!_cycleActive) {
        // Start of a new cycle: re-read config so a new upload takes effect without reboot
        applyLogLevel();
        readConfig();
        _loopTask.setInterval((_enabled ? _intervalS : PVPUSH_DISABLED_RECHECK_S) * TASK_SECOND);

        if (!_enabled) {
            return;
        }
        if (!NetworkSettings.isConnected()) {
            ESP_LOGD(TAG, "Network not connected, skipping cycle");
            return;
        }

        _cycleActive = true;
        _invPos = 0;
        _cycleStartMs = millis();
    }

    // Don't block the scheduler while a radio command is in flight
    if (!Hoymiles.isAllRadioIdle()) {
        if (millis() - _cycleStartMs > PVPUSH_RADIO_WAIT_MAX_MS) {
            ESP_LOGW(TAG, "Radio busy for %d s, skipping cycle", PVPUSH_RADIO_WAIT_MAX_MS / 1000);
            _cycleActive = false;
            return;
        }
        _loopTask.forceNextIteration();
        return;
    }

    // Handle at most one inverter per scheduler iteration to keep the blocking time bounded
    if (_invPos >= Hoymiles.getNumInverters()) {
        _cycleActive = false;
        return;
    }

    auto inv = Hoymiles.getInverterByPos(_invPos++);
    if (inv != nullptr) {
        const uint32_t lastUpdate = inv->Statistics()->getLastUpdate();
        const uint32_t ageMs = millis() - lastUpdate;
        const bool fresh = lastUpdate > 0 && ageMs < 2 * _intervalS * 1000;

        if (!inv->isReachable() || !fresh) {
            ESP_LOGD(TAG, "%s: no fresh data (reachable=%d, age=%" PRIu32 " s), not sent",
                inv->serialString().c_str(), inv->isReachable(), lastUpdate > 0 ? ageMs / 1000 : 0);
        } else {
            String body;
            if (buildPayload(inv.get(), body)) {
                post(inv->serialString(), body);
            }
        }
    }

    if (_invPos < Hoymiles.getNumInverters()) {
        _loopTask.forceNextIteration();
    } else {
        _cycleActive = false;
    }
}

// Adds a statistic value to obj[key], rounded to the field's precision.
// kWh fields are converted to Wh. Fields the inverter doesn't provide are skipped.
static bool addField(JsonObject obj, const char* key, StatisticsParser* stats,
    const ChannelType_t type, const ChannelNum_t ch, const FieldId_t fld)
{
    if (!stats->hasChannelFieldValue(type, ch, fld)) {
        return false;
    }
    double value = stats->getChannelFieldValue(type, ch, fld);
    int digits = stats->getChannelFieldDigits(type, ch, fld);
    if (strcmp(stats->getChannelFieldUnit(type, ch, fld), "kWh") == 0) {
        value *= 1000.0;
        digits = std::max(0, digits - 3);
    }
    if (!std::isfinite(value)) {
        return false;
    }
    const double scale = std::pow(10.0, digits);
    obj[key] = std::round(value * scale) / scale;
    return true;
}

bool PvPushClass::buildPayload(InverterAbstract* inv, String& out)
{
    StatisticsParser* stats = inv->Statistics();

    JsonDocument doc;
    JsonObject root = doc.to<JsonObject>();
    root["serial"] = inv->serialString();

    // Inverter totals: OpenDTU keeps them in TYPE_INV (most models) or TYPE_AC (some older ones)
    if (!addField(root, "yieldTotalWh", stats, TYPE_INV, CH0, FLD_YT)) {
        addField(root, "yieldTotalWh", stats, TYPE_AC, CH0, FLD_YT);
    }
    if (!addField(root, "yieldDayWh", stats, TYPE_INV, CH0, FLD_YD)) {
        addField(root, "yieldDayWh", stats, TYPE_AC, CH0, FLD_YD);
    }
    addField(root, "powerW", stats, TYPE_AC, CH0, FLD_PAC);
    root["dataAgeS"] = (millis() - stats->getLastUpdate()) / 1000;

    JsonObject ac = root["ac"].to<JsonObject>();
    addField(ac, "powerW", stats, TYPE_AC, CH0, FLD_PAC);
    addField(ac, "voltageV", stats, TYPE_AC, CH0, FLD_UAC);
    addField(ac, "frequencyHz", stats, TYPE_AC, CH0, FLD_F);

    JsonArray dc = root["dc"].to<JsonArray>();
    for (auto& c : stats->getChannelsByType(TYPE_DC)) {
        JsonObject ch = dc.add<JsonObject>();
        addField(ch, "powerW", stats, TYPE_DC, c, FLD_PDC);
        addField(ch, "voltageV", stats, TYPE_DC, c, FLD_UDC);
        addField(ch, "currentA", stats, TYPE_DC, c, FLD_IDC);
        addField(ch, "yieldTotalWh", stats, TYPE_DC, c, FLD_YT);
    }

    addField(root, "temperatureC", stats, TYPE_INV, CH0, FLD_T);
    root["fw"] = String(__COMPILED_GIT_HASH__) + "-pvpush";

    if (doc.overflowed()) {
        ESP_LOGE(TAG, "Out of memory building JSON");
        return false;
    }
    serializeJson(doc, out);
    return true;
}

void PvPushClass::post(const String& serial, const String& body)
{
    const uint32_t freeHeap = ESP.getFreeHeap();
    if (freeHeap < PVPUSH_MIN_FREE_HEAP) {
        ESP_LOGW(TAG, "%s: not sent, free heap too low for TLS (%" PRIu32 " bytes)", serial.c_str(), freeHeap);
        return;
    }

    const uint32_t start = millis();
    int code;
    char tlsError[100] = "";
    {
        WiFiClientSecure client;
        client.setCACert(PVPUSH_ROOT_CA); // validate against GTS roots, never setInsecure()
        client.setHandshakeTimeout(PVPUSH_TIMEOUT_MS / 1000);

        HTTPClient http;
        http.setConnectTimeout(PVPUSH_TIMEOUT_MS);
        http.setTimeout(PVPUSH_TIMEOUT_MS);
        http.setReuse(false);

        if (!http.begin(client, _url)) {
            ESP_LOGE(TAG, "%s: invalid url", serial.c_str());
            return;
        }
        http.addHeader("Authorization", "Bearer " + _key);
        http.addHeader("Content-Type", "application/json");

        code = http.POST(body);
        if (code < 0) {
            client.lastError(tlsError, sizeof(tlsError));
        }
        http.end();
    }
    const uint32_t durationMs = millis() - start;

    if (code >= 200 && code < 300) {
        ESP_LOGI(TAG, "%s: POST ok, HTTP %d (%" PRIu32 " ms, %u bytes)", serial.c_str(), code, durationMs, body.length());
    } else if (code > 0) {
        ESP_LOGW(TAG, "%s: POST rejected, HTTP %d (%" PRIu32 " ms)", serial.c_str(), code, durationMs);
    } else {
        ESP_LOGE(TAG, "%s: POST failed: %s (%d)%s%s (%" PRIu32 " ms)", serial.c_str(),
            HTTPClient::errorToString(code).c_str(), code,
            tlsError[0] ? ", TLS: " : "", tlsError, durationMs);
    }

    if (!_heapLogged) {
        _heapLogged = true;
        ESP_LOGI(TAG, "Heap after first POST: free %" PRIu32 ", min free %" PRIu32 ", largest block %" PRIu32 " (before: free %" PRIu32 ")",
            ESP.getFreeHeap(), ESP.getMinFreeHeap(), ESP.getMaxAllocHeap(), freeHeap);
    }
}
