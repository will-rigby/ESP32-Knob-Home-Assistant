#include "ha_client.h"

#include <Arduino.h>
#include <WiFi.h>
#include <HTTPClient.h>
#include <WiFiClientSecure.h>
#include <ArduinoJson.h>
#include <ArduinoWebsockets.h>
#include "ha_config.h"

using namespace websockets;

namespace {

constexpr size_t kMaxAreas = 16;
constexpr size_t kMaxLights = 12;
constexpr size_t kMaxTemperatureEntities = 8;
constexpr uint16_t kDefaultMinColorTempKelvin = 2200;
constexpr uint16_t kDefaultMaxColorTempKelvin = 6500;
constexpr unsigned long kLocalOverrideWindowMs = 10000;
constexpr unsigned long kReconnectIntervalMs = 5000;
constexpr unsigned long kRefreshIntervalMs = 30000;
constexpr unsigned long kWifiRetryIntervalMs = 15000;

WebsocketsClient gClient;
HAAreaState gAreas[kMaxAreas];
HALightState gLights[kMaxLights];
String gTemperatureEntities[kMaxTemperatureEntities];
size_t gAreaCount = 0;
size_t gLightCount = 0;
size_t gTemperatureEntityCount = 0;
size_t gSelectedAreaIndex = 0;
bool gWsConfigured = false;
bool gAuthenticated = false;
bool gReady = false;
bool gHaveAreaSelection = false;
bool gTemperatureValid = false;
bool gSunValid = false;
bool gSunDown = false;
float gTemperatureC = 0.0f;
unsigned long gLastConnectAttemptMs = 0;
unsigned long gLastRefreshMs = 0;
unsigned long gLastWifiBeginMs = 0;
// HA requires websocket message ids to increase monotonically for the life of the connection.
uint32_t gNextMessageId = 1;
uint32_t gMsgAreaList = 0;
uint32_t gMsgExtractTarget = 0;
uint32_t gMsgGetStates = 0;
uint32_t gMsgSubscribeStateChanged = 0;
uint32_t gMsgUnsubscribeStateChanged = 0;
uint32_t gActiveStateSubscription = 0;
String gLastHttpStatus = "";
String gStatus = "Not started";
bool gUseTriggerSubscription = true;
unsigned long gIgnoreLightStateEventsUntilMs = 0;

int findLightIndexByEntityId(const String &entityId);
void updateLightFromState(HALightState &light, JsonObjectConst state);
void updateTemperatureFromState(const String &entityId, JsonObjectConst state);
void beginLocalOverrideWindow();

enum class LightTargetCapability {
    Any,
    Color,
    ColorTemp,
};

// Converts Home Assistant mired values into kelvin for a consistent UI model.
uint16_t miredsToKelvin(int mireds)
{
    if (mireds <= 0) {
        return 0;
    }
    return static_cast<uint16_t>((1000000UL + static_cast<unsigned long>(mireds / 2)) / static_cast<unsigned long>(mireds));
}

// Keeps reported or selected kelvin values within a valid min/max range.
uint16_t clampKelvinToRange(uint16_t kelvin, uint16_t minKelvin, uint16_t maxKelvin)
{
    if (minKelvin == 0 || maxKelvin == 0) {
        return kelvin;
    }
    if (minKelvin > maxKelvin) {
        const uint16_t swapValue = minKelvin;
        minKelvin = maxKelvin;
        maxKelvin = swapValue;
    }
    return static_cast<uint16_t>(constrain(kelvin, minKelvin, maxKelvin));
}

// Tries Home Assistant's kelvin or mired attributes and falls back to project defaults.
void readColorTempRangeKelvin(JsonObjectConst attributes, uint16_t *minKelvin, uint16_t *maxKelvin)
{
    uint16_t parsedMinKelvin = 0;
    uint16_t parsedMaxKelvin = 0;

    if (attributes["min_color_temp_kelvin"].is<int>()) {
        parsedMinKelvin = static_cast<uint16_t>(max(attributes["min_color_temp_kelvin"].as<int>(), 1));
    }
    if (attributes["max_color_temp_kelvin"].is<int>()) {
        parsedMaxKelvin = static_cast<uint16_t>(max(attributes["max_color_temp_kelvin"].as<int>(), 1));
    }

    if ((parsedMinKelvin == 0 || parsedMaxKelvin == 0) &&
        attributes["min_mireds"].is<int>() && attributes["max_mireds"].is<int>()) {
        const int minMireds = attributes["min_mireds"].as<int>();
        const int maxMireds = attributes["max_mireds"].as<int>();
        if (minMireds > 0) {
            parsedMaxKelvin = miredsToKelvin(minMireds);
        }
        if (maxMireds > 0) {
            parsedMinKelvin = miredsToKelvin(maxMireds);
        }
    }

    if (parsedMinKelvin == 0) {
        parsedMinKelvin = kDefaultMinColorTempKelvin;
    }
    if (parsedMaxKelvin == 0) {
        parsedMaxKelvin = kDefaultMaxColorTempKelvin;
    }
    if (parsedMinKelvin > parsedMaxKelvin) {
        const uint16_t swapValue = parsedMinKelvin;
        parsedMinKelvin = parsedMaxKelvin;
        parsedMaxKelvin = swapValue;
    }

    *minKelvin = parsedMinKelvin;
    *maxKelvin = parsedMaxKelvin;
}

// Reads the current color temperature in kelvin regardless of HA attribute format.
uint16_t readCurrentColorTempKelvin(JsonObjectConst attributes)
{
    if (attributes["color_temp_kelvin"].is<int>()) {
        return static_cast<uint16_t>(max(attributes["color_temp_kelvin"].as<int>(), 1));
    }
    if (attributes["color_temp"].is<int>()) {
        return miredsToKelvin(attributes["color_temp"].as<int>());
    }
    return 0;
}

// Appends matching light entity ids to a service target so color operations only affect supported lights.
size_t appendTargetLightEntityIds(JsonObject target, LightTargetCapability capability)
{
    JsonArray entityIds = target["entity_id"].to<JsonArray>();
    size_t addedCount = 0;

    for (size_t i = 0; i < gLightCount; ++i) {
        const HALightState &light = gLights[i];
        if (!light.valid || !light.isAvailable) {
            continue;
        }

        const bool matchesCapability = capability == LightTargetCapability::Any ||
            (capability == LightTargetCapability::Color && light.supportsColor) ||
            (capability == LightTargetCapability::ColorTemp && light.supportsColorTemp);
        if (!matchesCapability) {
            continue;
        }

        entityIds.add(light.entityId);
        ++addedCount;
    }

    return addedCount;
}

// Returns true when a config value still contains its placeholder text.
bool hasPlaceholder(const char *value)
{
    return String(value).startsWith("YOUR_");
}

// Clears the cached HA area list.
void clearAreas()
{
    for (size_t i = 0; i < kMaxAreas; ++i) {
        gAreas[i] = {};
    }
    gAreaCount = 0;
}

// Clears the tracked lights and temperature entities for the current area.
void clearLights()
{
    for (size_t i = 0; i < kMaxLights; ++i) {
        gLights[i] = {};
    }
    for (size_t i = 0; i < kMaxTemperatureEntities; ++i) {
        gTemperatureEntities[i] = "";
    }
    gLightCount = 0;
    gTemperatureEntityCount = 0;
    gTemperatureValid = false;
    gTemperatureC = 0.0f;
}

// Serializes and sends a JSON command over the HA websocket.
void sendJson(const JsonDocument &doc)
{
    String payload;
    serializeJson(doc, payload);
    gClient.send(payload);
}

// Returns true when the selected area index points at a valid loaded area.
bool selectedAreaAvailable()
{
    return gHaveAreaSelection && gSelectedAreaIndex < gAreaCount && gAreas[gSelectedAreaIndex].valid;
}

// Allocates the next monotonically increasing websocket message id.
uint32_t nextMessageId()
{
    return gNextMessageId++;
}

// Builds the base Home Assistant HTTP URL from the configured host and port.
String makeBaseUrl()
{
    String url = HA_USE_SSL ? "https://" : "http://";
    url += HA_HOST;
    url += ":";
    url += String(HA_PORT);
    return url;
}

// Converts common HTTP status codes into human-readable text for USB logging.
String makeHttpStatusText(int code)
{
    switch (code) {
    case 200:
        return "200 OK";
    case 201:
        return "201 Created";
    case 400:
        return "400 Bad Request";
    case 401:
        return "401 Unauthorized";
    case 404:
        return "404 Not Found";
    case 405:
        return "405 Method Not Allowed";
    default:
        return String(code);
    }
}

// Updates the public ready flag and status once area state has been refreshed.
void updateReadyStatus()
{
    gReady = selectedAreaAvailable() && gLightCount > 0;
    gStatus = gReady ? "Area ready" : "Area has no light state";
}

// Labels websocket request ids so errors can say which request failed.
String requestLabelForId(uint32_t id)
{
    if (id == gMsgAreaList) {
        return "Area request";
    }
    if (id == gMsgExtractTarget) {
        return "Entity request";
    }
    if (id == gMsgGetStates) {
        return "State request";
    }
    if (id == gMsgSubscribeStateChanged) {
        return gUseTriggerSubscription ? "Trigger subscribe" : "Event subscribe";
    }
    if (id == gMsgUnsubscribeStateChanged) {
        return "Unsubscribe";
    }
    return "Service";
}

// Fetches a single tracked entity state over HTTP and folds it into local cache.
bool fetchStateForEntity(const String &entityId)
{
    HTTPClient http;
    const String url = makeBaseUrl() + "/api/states/" + entityId;
    gLastHttpStatus = "";
    String responseBody;

#if HA_USE_SSL
    WiFiClientSecure secureClient;
    secureClient.setInsecure();
    secureClient.setTimeout(5000);
    if (!http.begin(secureClient, url)) {
        gStatus = "State HTTP begin failed";
        return false;
    }
#else
    WiFiClient client;
    client.setTimeout(5000);
    if (!http.begin(client, url)) {
        gStatus = "State HTTP begin failed";
        return false;
    }
#endif

    http.setReuse(false);
    http.addHeader("Authorization", String("Bearer ") + HA_ACCESS_TOKEN, true, true);
    http.addHeader("Accept", "application/json");
    http.addHeader("Content-Type", "application/json");

    const int httpCode = http.GET();
    gLastHttpStatus = makeHttpStatusText(httpCode);
    responseBody = http.getString();
    if (httpCode != 200) {
        String status = String("State HTTP ") + gLastHttpStatus + " " + entityId;
        if (!responseBody.isEmpty()) {
            responseBody.replace('\n', ' ');
            responseBody.replace('\r', ' ');
            if (responseBody.length() > 80) {
                responseBody = responseBody.substring(0, 80);
            }
            status += " ";
            status += responseBody;
        }
        gStatus = status;
        http.end();
        return false;
    }

    StaticJsonDocument<4096> doc;
    const DeserializationError error = deserializeJson(doc, responseBody);
    http.end();

    if (error) {
        gStatus = String("State parse failed ") + entityId;
        return false;
    }

    JsonObjectConst state = doc.as<JsonObjectConst>();
    if (state.isNull()) {
        gStatus = String("State missing ") + entityId;
        return false;
    }

    // Initial room state is fetched per tracked entity rather than pulling all HA states at once.
    const int lightIndex = findLightIndexByEntityId(entityId);
    if (lightIndex >= 0) {
        updateLightFromState(gLights[lightIndex], state);
        return true;
    }

    if (entityId.startsWith("sensor.")) {
        updateTemperatureFromState(entityId, state);
        return true;
    }

    return false;
}

// Fetches `sun.sun` so the UI can decide whether to dim the display at night.
void fetchSunState()
{
    HTTPClient http;
    const String url = makeBaseUrl() + "/api/states/sun.sun";

#if HA_USE_SSL
    WiFiClientSecure secureClient;
    secureClient.setInsecure();
    secureClient.setTimeout(5000);
    if (!http.begin(secureClient, url)) {
        return;
    }
#else
    WiFiClient client;
    client.setTimeout(5000);
    if (!http.begin(client, url)) {
        return;
    }
#endif

    http.setReuse(false);
    http.addHeader("Authorization", String("Bearer ") + HA_ACCESS_TOKEN, true, true);
    http.addHeader("Accept", "application/json");

    const int httpCode = http.GET();
    if (httpCode != 200) {
        http.end();
        return;
    }

    StaticJsonDocument<1024> doc;
    const DeserializationError error = deserializeJson(doc, http.getString());
    http.end();
    if (error) {
        return;
    }

    // `sun.sun` is enough to decide whether the panel should dim with the room at night.
    const char *state = doc["state"];
    if (state == nullptr) {
        return;
    }

    gSunDown = String(state) == "below_horizon";
    gSunValid = true;
}

// Cancels the current realtime subscription before switching areas or reconnecting.
void unsubscribeStateChangedSubscription()
{
    if (!gAuthenticated || gActiveStateSubscription == 0) {
        return;
    }

    StaticJsonDocument<128> doc;
    gMsgUnsubscribeStateChanged = nextMessageId();
    doc["id"] = gMsgUnsubscribeStateChanged;
    doc["type"] = "unsubscribe_events";
    doc["subscription"] = gActiveStateSubscription;
    sendJson(doc);
    gActiveStateSubscription = 0;
    gStatus = "Unsubscribing state updates";
}

// Requests the Home Assistant area registry list over the websocket API.
void requestAreaList()
{
    if (!gAuthenticated) {
        return;
    }

    StaticJsonDocument<96> doc;
    gMsgAreaList = nextMessageId();
    doc["id"] = gMsgAreaList;
    doc["type"] = "config/area_registry/list";
    sendJson(doc);
    gStatus = "Requesting areas";
}

// Expands the selected area into referenced entities so lights and sensors can be tracked.
void requestSelectedAreaEntities()
{
    if (!gAuthenticated || !selectedAreaAvailable()) {
        return;
    }

    StaticJsonDocument<256> doc;
    gMsgExtractTarget = nextMessageId();
    doc["id"] = gMsgExtractTarget;
    doc["type"] = "extract_from_target";
    JsonObject target = doc["target"].to<JsonObject>();
    JsonArray areas = target["area_id"].to<JsonArray>();
    areas.add(gAreas[gSelectedAreaIndex].areaId);
    doc["expand_group"] = true;
    sendJson(doc);
    gStatus = "Requesting area entities";
}

// Refreshes only the selected area's tracked entity states over HTTP.
void requestStates()
{
    if (!gAuthenticated || !selectedAreaAvailable()) {
        return;
    }

    gStatus = "Requesting states";

    bool anyStateLoaded = false;
    for (size_t i = 0; i < gLightCount; ++i) {
        anyStateLoaded = fetchStateForEntity(gLights[i].entityId) || anyStateLoaded;
    }
    for (size_t i = 0; i < gTemperatureEntityCount; ++i) {
        anyStateLoaded = fetchStateForEntity(gTemperatureEntities[i]) || anyStateLoaded;
    }

    if (!anyStateLoaded && !gLastHttpStatus.isEmpty()) {
        return;
    }

    fetchSunState();
    updateReadyStatus();
}

// Subscribes to realtime updates for the currently tracked entities, with fallback behavior.
void requestStateChangedSubscription()
{
    if (!gAuthenticated) {
        return;
    }

    const size_t trackedEntityCount = gLightCount + gTemperatureEntityCount;
    if (trackedEntityCount == 0) {
        return;
    }

    unsubscribeStateChangedSubscription();

    StaticJsonDocument<1024> doc;
    gMsgSubscribeStateChanged = nextMessageId();
    doc["id"] = gMsgSubscribeStateChanged;
    if (gUseTriggerSubscription) {
        // Prefer a narrow subscription for only the current area's entities.
        doc["type"] = "subscribe_trigger";
        JsonObject trigger = doc["trigger"].to<JsonObject>();
        trigger["platform"] = "state";
        JsonArray entityIds = trigger["entity_id"].to<JsonArray>();
        for (size_t i = 0; i < gLightCount; ++i) {
            entityIds.add(gLights[i].entityId);
        }
        for (size_t i = 0; i < gTemperatureEntityCount; ++i) {
            entityIds.add(gTemperatureEntities[i]);
        }
    } else {
        // Fall back to the broader event feed if the filtered subscription is not accepted.
        doc["type"] = "subscribe_events";
        doc["event_type"] = "state_changed";
    }
    sendJson(doc);
    gStatus = gUseTriggerSubscription ? "Subscribing filtered state" : "Subscribing state_changed";
}

// Converts an entity id like `light.bedroom_lamp` into a readable default label.
String makeFriendlyName(const String &entityId)
{
    String name = entityId;
    const int dot = name.indexOf('.');
    if (dot >= 0) {
        name = name.substring(dot + 1);
    }
    name.replace('_', ' ');
    if (!name.isEmpty()) {
        name.setCharAt(0, static_cast<char>(toupper(name[0])));
    }
    return name;
}

// Finds the cached light index for an entity id, or -1 if it is not tracked.
int findLightIndexByEntityId(const String &entityId)
{
    for (size_t i = 0; i < gLightCount; ++i) {
        if (gLights[i].entityId == entityId) {
            return static_cast<int>(i);
        }
    }
    return -1;
}

// Returns true when any supported color mode implies full RGB-style control.
bool lightSupportsColorModes(JsonVariantConst colorModes)
{
    if (!colorModes.is<JsonArrayConst>()) {
        return false;
    }

    for (JsonVariantConst mode : colorModes.as<JsonArrayConst>()) {
        const String value = mode.as<const char *>();
        if (value == "rgb" || value == "rgbw" || value == "rgbww" || value == "hs" || value == "xy") {
            return true;
        }
    }
    return false;
}

// Returns true when a supported color mode list includes color temperature control.
bool lightSupportsColorTempModes(JsonVariantConst colorModes)
{
    if (!colorModes.is<JsonArrayConst>()) {
        return false;
    }

    for (JsonVariantConst mode : colorModes.as<JsonArrayConst>()) {
        const String value = mode.as<const char *>();
        if (value == "color_temp") {
            return true;
        }
    }
    return false;
}

// Returns true when the current state payload indicates direct color control even if supported_color_modes is missing.
bool lightStateIndicatesColorSupport(JsonObjectConst attributes)
{
    const char *colorMode = attributes["color_mode"];
    if (colorMode != nullptr) {
        const String mode = colorMode;
        if (mode == "rgb" || mode == "rgbw" || mode == "rgbww" || mode == "hs" || mode == "xy") {
            return true;
        }
    }

    const JsonArrayConst rgbColor = attributes["rgb_color"].as<JsonArrayConst>();
    if (!rgbColor.isNull() && rgbColor.size() >= 3) {
        return true;
    }

    const JsonArrayConst hsColor = attributes["hs_color"].as<JsonArrayConst>();
    if (!hsColor.isNull() && hsColor.size() >= 2) {
        return true;
    }

    const JsonArrayConst xyColor = attributes["xy_color"].as<JsonArrayConst>();
    if (!xyColor.isNull() && xyColor.size() >= 2) {
        return true;
    }

    return false;
}

// Returns true when the current state payload indicates white temperature control even if supported_color_modes is missing.
bool lightStateIndicatesColorTempSupport(JsonObjectConst attributes)
{
    const char *colorMode = attributes["color_mode"];
    if (colorMode != nullptr && String(colorMode) == "color_temp") {
        return true;
    }

    return attributes["color_temp_kelvin"].is<int>() ||
           attributes["color_temp"].is<int>() ||
           attributes["min_color_temp_kelvin"].is<int>() ||
           attributes["max_color_temp_kelvin"].is<int>() ||
           (attributes["min_mireds"].is<int>() && attributes["max_mireds"].is<int>());
}

// Returns true when the payload contains enough information to intentionally update RGB capability.
bool lightStateHasExplicitColorSupportInfo(JsonObjectConst attributes)
{
    return attributes["supported_color_modes"].is<JsonArrayConst>() ||
           attributes["color_mode"].is<const char *>() ||
           attributes["rgb_color"].is<JsonArrayConst>() ||
           attributes["hs_color"].is<JsonArrayConst>() ||
           attributes["xy_color"].is<JsonArrayConst>();
}

// Returns true when the payload contains enough information to intentionally update white-temp capability.
bool lightStateHasExplicitColorTempSupportInfo(JsonObjectConst attributes)
{
    return attributes["supported_color_modes"].is<JsonArrayConst>() ||
           attributes["color_mode"].is<const char *>() ||
           attributes["color_temp_kelvin"].is<int>() ||
           attributes["color_temp"].is<int>() ||
           attributes["min_color_temp_kelvin"].is<int>() ||
           attributes["max_color_temp_kelvin"].is<int>() ||
           attributes["min_mireds"].is<int>() ||
           attributes["max_mireds"].is<int>();
}

// Packs 8-bit RGB values into RGB565 for the UI arc color.
uint16_t rgb888To565(uint8_t red, uint8_t green, uint8_t blue)
{
    return static_cast<uint16_t>(((red & 0xF8) << 8) | ((green & 0xFC) << 3) | (blue >> 3));
}

// Updates one cached light from a Home Assistant state object.
void updateLightFromState(HALightState &light, JsonObjectConst state)
{
    const char *friendlyName = state["attributes"]["friendly_name"];
    if (friendlyName != nullptr) {
        light.name = friendlyName;
    }

    const char *haState = state["state"];
    const String stateText = haState != nullptr ? String(haState) : String();
    light.isAvailable = haState != nullptr && stateText != "unavailable" && stateText != "unknown";
    light.isOn = light.isAvailable && stateText == "on";

    if (!light.isAvailable) {
        light.brightnessPercent = 0;
        light.colorTempKelvin = 0;
        light.minColorTempKelvin = 0;
        light.maxColorTempKelvin = 0;
        light.supportsColor = false;
        light.supportsColorTemp = false;
        return;
    }

    if (state["attributes"]["brightness"].is<int>()) {
        const int brightness = state["attributes"]["brightness"].as<int>();
        light.brightnessPercent = constrain(map(brightness, 0, 255, 0, 100), 0, 100);
    } else {
        light.brightnessPercent = light.isOn ? 100 : 0;
    }

    const JsonObjectConst attributes = state["attributes"].as<JsonObjectConst>();
    if (lightStateHasExplicitColorSupportInfo(attributes)) {
        light.supportsColor = lightSupportsColorModes(attributes["supported_color_modes"]) ||
                              lightStateIndicatesColorSupport(attributes);
    }
    if (lightStateHasExplicitColorTempSupportInfo(attributes)) {
        light.supportsColorTemp = lightSupportsColorTempModes(attributes["supported_color_modes"]) ||
                                  lightStateIndicatesColorTempSupport(attributes);
    }

    light.colorTempKelvin = 0;
    light.minColorTempKelvin = 0;
    light.maxColorTempKelvin = 0;
    if (light.supportsColorTemp) {
        readColorTempRangeKelvin(attributes, &light.minColorTempKelvin, &light.maxColorTempKelvin);
        const uint16_t currentKelvin = readCurrentColorTempKelvin(attributes);
        if (currentKelvin != 0) {
            light.colorTempKelvin = clampKelvinToRange(currentKelvin, light.minColorTempKelvin, light.maxColorTempKelvin);
        } else {
            light.colorTempKelvin = static_cast<uint16_t>((light.minColorTempKelvin + light.maxColorTempKelvin) / 2);
        }
    }

    JsonArrayConst rgbColor = attributes["rgb_color"].as<JsonArrayConst>();
    if (!rgbColor.isNull() && rgbColor.size() >= 3) {
        light.red = static_cast<uint8_t>(rgbColor[0].as<int>());
        light.green = static_cast<uint8_t>(rgbColor[1].as<int>());
        light.blue = static_cast<uint8_t>(rgbColor[2].as<int>());
    }
}

// Updates the cached area temperature if the entity belongs to the selected room.
void updateTemperatureFromState(const String &entityId, JsonObjectConst state)
{
    bool trackedTemperatureEntity = false;
    for (size_t i = 0; i < gTemperatureEntityCount; ++i) {
        if (gTemperatureEntities[i] == entityId) {
            trackedTemperatureEntity = true;
            break;
        }
    }
    if (!trackedTemperatureEntity) {
        return;
    }

    const char *deviceClass = state["attributes"]["device_class"];
    if (deviceClass == nullptr || String(deviceClass) != "temperature") {
        return;
    }

    const char *rawState = state["state"];
    if (rawState == nullptr) {
        return;
    }

    const float temperature = String(rawState).toFloat();
    if (!isnan(temperature)) {
        gTemperatureC = temperature;
        gTemperatureValid = true;
    }
}

// Applies the persisted selection once fresh areas have been loaded.
void selectInitialArea()
{
    if (gAreaCount == 0) {
        gHaveAreaSelection = false;
        return;
    }

    if (gSelectedAreaIndex >= gAreaCount) {
        gSelectedAreaIndex = 0;
    }
    gHaveAreaSelection = true;
}

// Parses the websocket area list result into the local area cache.
void handleAreaListResult(JsonDocument &doc)
{
    clearAreas();

    JsonArray areas = doc["result"].as<JsonArray>();
    if (areas.isNull()) {
        gStatus = "Area list missing";
        return;
    }

    for (JsonObject area : areas) {
        if (gAreaCount >= kMaxAreas) {
            break;
        }

        const char *areaId = area["area_id"];
        const char *name = area["name"];
        if (areaId == nullptr || name == nullptr) {
            continue;
        }

        HAAreaState &entry = gAreas[gAreaCount++];
        entry.areaId = areaId;
        entry.name = name;
        entry.valid = true;
    }

    selectInitialArea();
    if (!selectedAreaAvailable()) {
        gStatus = "No areas found";
        return;
    }

    gStatus = "Areas loaded";
    requestSelectedAreaEntities();
}

// Parses the selected area's referenced entities into tracked lights and sensors.
void handleExtractResult(JsonDocument &doc)
{
    clearLights();

    JsonArray entities = doc["result"]["referenced_entities"].as<JsonArray>();
    if (entities.isNull()) {
        gStatus = "Area lookup returned no entities";
        return;
    }

    for (JsonVariant value : entities) {
        const char *entity = value.as<const char *>();
        if (entity == nullptr) {
            continue;
        }

        String entityId = entity;
        if (entityId.startsWith("sensor.")) {
            if (gTemperatureEntityCount < kMaxTemperatureEntities) {
                gTemperatureEntities[gTemperatureEntityCount++] = entityId;
            }
            continue;
        }

        if (!entityId.startsWith("light.")) {
            continue;
        }

        if (gLightCount >= kMaxLights) {
            break;
        }

        HALightState &light = gLights[gLightCount++];
        light.entityId = entityId;
        light.name = makeFriendlyName(entityId);
        light.brightnessPercent = 0;
        light.red = 0xFE;
        light.green = 0xC0;
        light.blue = 0x00;
        light.isOn = false;
        light.supportsColor = false;
        light.supportsColorTemp = false;
        light.colorTempKelvin = 0;
        light.minColorTempKelvin = 0;
        light.maxColorTempKelvin = 0;
        light.valid = true;
    }

    requestStateChangedSubscription();
    gStatus = gLightCount > 0 ? "Area lights loaded" : "No lights found in area";
    requestStates();
}

// Handles all inbound websocket messages from Home Assistant.
void handleMessage(WebsocketsMessage message)
{
    DynamicJsonDocument doc(16384);
    const auto error = deserializeJson(doc, message.data());
    if (error) {
        gStatus = "Failed to parse HA message";
        return;
    }

    const String type = doc["type"] | "";
    if (type == "auth_required") {
        StaticJsonDocument<384> auth;
        auth["type"] = "auth";
        auth["access_token"] = HA_ACCESS_TOKEN;
        sendJson(auth);
        gStatus = "Authenticating";
        return;
    }

    if (type == "auth_ok") {
        gAuthenticated = true;
        gStatus = "Authenticated";
        requestAreaList();
        return;
    }

    if (type == "auth_invalid") {
        gAuthenticated = false;
        gReady = false;
        gStatus = "HA auth invalid";
        return;
    }

    if (type == "event") {
        const uint32_t id = doc["id"] | 0;
        if (id == gActiveStateSubscription || id == gMsgSubscribeStateChanged) {
            // Accept both trigger-style and plain state_changed payload shapes.
            JsonObjectConst newState = doc["event"]["variables"]["trigger"]["to_state"].as<JsonObjectConst>();
            if (newState.isNull()) {
                newState = doc["event"]["data"]["new_state"].as<JsonObjectConst>();
            }

            const char *entity = doc["event"]["variables"]["trigger"]["entity_id"];
            if (entity == nullptr) {
                entity = doc["event"]["data"]["entity_id"];
            }
            if (entity == nullptr && !newState.isNull()) {
                entity = newState["entity_id"];
            }
            if (entity != nullptr && !newState.isNull()) {
                const String entityId = entity;
                const int lightIndex = findLightIndexByEntityId(entityId);
                if (lightIndex >= 0) {
                    if (millis() < gIgnoreLightStateEventsUntilMs) {
                        return;
                    }
                    updateLightFromState(gLights[lightIndex], newState);
                    gStatus = "State changed";
                } else if (entityId.startsWith("sensor.")) {
                    updateTemperatureFromState(entityId, newState);
                    gStatus = "State changed";
                }
            }
        }
        return;
    }

    if (type != "result") {
        return;
    }

    const bool success = doc["success"] | false;
    if (!success) {
        const char *messageText = doc["error"]["message"];
        const char *errorCode = doc["error"]["code"];
        const uint32_t failedId = doc["id"] | 0;
        const bool isTrackedRequest = failedId == gMsgAreaList || failedId == gMsgExtractTarget ||
                                      failedId == gMsgGetStates || failedId == gMsgSubscribeStateChanged;
        if (failedId == gMsgSubscribeStateChanged && gUseTriggerSubscription) {
            // Some HA setups reject subscribe_trigger here; retry immediately with subscribe_events.
            gUseTriggerSubscription = false;
            gStatus = "Trigger subscribe failed, retrying events";
            requestStateChangedSubscription();
            return;
        }
        if (!isTrackedRequest) {
            String status = "Service failed";
            if (errorCode != nullptr) {
                status += " [";
                status += errorCode;
                status += "]";
            }
            if (messageText != nullptr) {
                status += " ";
                status += messageText;
            }
            gStatus = status;
        } else {
            String status = requestLabelForId(failedId) + " failed";
            if (errorCode != nullptr) {
                status += " [";
                status += errorCode;
                status += "]";
            }
            if (messageText != nullptr) {
                status += " ";
                status += messageText;
            }
            gStatus = status;
        }
        return;
    }

    const uint32_t id = doc["id"] | 0;
    if (id == gMsgAreaList) {
        handleAreaListResult(doc);
    } else if (id == gMsgExtractTarget) {
        handleExtractResult(doc);
    } else if (id == gMsgSubscribeStateChanged) {
        gActiveStateSubscription = gMsgSubscribeStateChanged;
        gStatus = gUseTriggerSubscription ? "Subscribed filtered state" : "Subscribed state_changed";
    } else if (id == gMsgUnsubscribeStateChanged) {
        gStatus = "Unsubscribed state_changed";
    } else {
        const char *contextId = doc["result"]["context"]["id"];
        gStatus = contextId != nullptr ? String("Service ok ") + contextId : String("Service ok");
        requestStates();
    }
}

// Tracks websocket connection lifecycle for reconnect and diagnostics.
void handleEvent(WebsocketsEvent event, String data)
{
    if (event == WebsocketsEvent::ConnectionOpened) {
        gStatus = "WS connected";
    } else if (event == WebsocketsEvent::ConnectionClosed) {
        gAuthenticated = false;
        gReady = false;
        gActiveStateSubscription = 0;
        gMsgSubscribeStateChanged = 0;
        gMsgUnsubscribeStateChanged = 0;
        gStatus = data.isEmpty() ? "WS disconnected" : String("WS disconnected ") + data;
    }
}

// Manages Wi-Fi connection and updates status text while associating.
bool wifiReady()
{
    if (WiFi.status() == WL_CONNECTED) {
        if (gStatus == "Connecting Wi-Fi" || gStatus == "Wi-Fi idle" || gStatus == "Wi-Fi SSID not found" ||
            gStatus == "Wi-Fi auth failed" || gStatus == "Wi-Fi connection lost") {
            gStatus = "Wi-Fi connected";
        }
        return true;
    }

    if (hasPlaceholder(HA_WIFI_SSID) || hasPlaceholder(HA_WIFI_PASSWORD)) {
        gStatus = "Set Wi-Fi credentials";
        return false;
    }

    const unsigned long now = millis();
    if (gLastWifiBeginMs == 0 || (now - gLastWifiBeginMs) >= kWifiRetryIntervalMs) {
        WiFi.persistent(false);
        WiFi.setAutoReconnect(true);
        WiFi.begin(HA_WIFI_SSID, HA_WIFI_PASSWORD);
        gStatus = "Connecting Wi-Fi";
        gLastWifiBeginMs = now;
        return false;
    }

    switch (WiFi.status()) {
    case WL_IDLE_STATUS:
        gStatus = "Wi-Fi idle";
        break;
    case WL_NO_SSID_AVAIL:
        gStatus = "Wi-Fi SSID not found";
        break;
    case WL_CONNECT_FAILED:
        gStatus = "Wi-Fi auth failed";
        break;
    case WL_CONNECTION_LOST:
        gStatus = "Wi-Fi connection lost";
        break;
    case WL_DISCONNECTED:
    default:
        gStatus = "Connecting Wi-Fi";
        break;
    }
    return WiFi.status() == WL_CONNECTED;
}

// Opens the HA websocket connection when Wi-Fi is available.
bool websocketReady()
{
    if (gAuthenticated || gClient.available()) {
        return true;
    }

    const unsigned long now = millis();
    if ((now - gLastConnectAttemptMs) < kReconnectIntervalMs) {
        return false;
    }
    gLastConnectAttemptMs = now;

    if (hasPlaceholder(HA_ACCESS_TOKEN) || hasPlaceholder(HA_HOST)) {
        gStatus = "Set HA token/host";
        return false;
    }

    String url = HA_USE_SSL ? "wss://" : "ws://";
    url += HA_HOST;
    url += ":";
    url += String(HA_PORT);
    url += "/api/websocket";

    gStatus = "Connecting HA websocket";
    if (!gClient.connect(url)) {
        gStatus = "HA websocket connect failed";
        return false;
    }

    return true;
}

// Starts a short window where subscribed light state events are ignored after a local change.
void beginLocalOverrideWindow()
{
    gIgnoreLightStateEventsUntilMs = millis() + kLocalOverrideWindowMs;
}

}  // namespace

// Initializes HA client state and registers websocket callbacks.
bool ha_client_begin()
{
    clearAreas();
    clearLights();
    gAuthenticated = false;
    gReady = false;
    gHaveAreaSelection = false;
    gTemperatureValid = false;
    gSunValid = false;
    gSunDown = false;
    gTemperatureC = 0.0f;
    gLastConnectAttemptMs = 0;
    gLastRefreshMs = 0;
    gLastWifiBeginMs = 0;
    gNextMessageId = 1;
    gMsgAreaList = 0;
    gMsgExtractTarget = 0;
    gMsgGetStates = 0;
    gMsgSubscribeStateChanged = 0;
    gMsgUnsubscribeStateChanged = 0;
    gActiveStateSubscription = 0;
    gUseTriggerSubscription = true;
    gIgnoreLightStateEventsUntilMs = 0;

    if (!gWsConfigured) {
        gClient.onMessage(handleMessage);
        gClient.onEvent(handleEvent);
        gWsConfigured = true;
    }

    gStatus = "HA client ready";
    return true;
}

// Services Wi-Fi, websocket traffic, and periodic area refreshes.
void ha_client_loop()
{
    if (!wifiReady()) {
        return;
    }

    if (!websocketReady()) {
        return;
    }

    gClient.poll();

    if (!gAuthenticated) {
        return;
    }

    const unsigned long now = millis();
    if ((now - gLastRefreshMs) >= kRefreshIntervalMs) {
        gLastRefreshMs = now;
        if (gAreaCount == 0) {
            requestAreaList();
        } else {
            requestSelectedAreaEntities();
        }
    }
}

// Returns whether the selected area currently has usable light state.
bool ha_client_ready()
{
    return gReady;
}

// Returns the current HA status string for USB logging and UI refresh decisions.
const char *ha_client_status()
{
    return gStatus.c_str();
}

// Returns the number of loaded Home Assistant areas.
size_t ha_client_area_count()
{
    return gAreaCount;
}

// Returns one cached Home Assistant area by index.
HAAreaState ha_client_area(size_t index)
{
    if (index >= gAreaCount) {
        return {};
    }
    return gAreas[index];
}

// Switches the selected area and reloads its tracked entities.
bool ha_client_set_selected_area_index(size_t index)
{
    if (index >= gAreaCount) {
        return false;
    }
    gSelectedAreaIndex = index;
    gHaveAreaSelection = true;
    unsubscribeStateChangedSubscription();
    clearLights();
    gReady = false;
    requestSelectedAreaEntities();
    return true;
}

// Returns the currently selected area index.
size_t ha_client_selected_area_index()
{
    return gSelectedAreaIndex;
}

// Returns the selected area's name or a placeholder when nothing is loaded yet.
String ha_client_selected_area_name()
{
    return selectedAreaAvailable() ? gAreas[gSelectedAreaIndex].name : String("Area");
}

// Returns the selected area's Home Assistant `area_id`.
String ha_client_selected_area_id()
{
    return selectedAreaAvailable() ? gAreas[gSelectedAreaIndex].areaId : String();
}

// Returns the number of tracked lights in the selected area.
size_t ha_client_light_count()
{
    return gLightCount;
}

// Returns one tracked light by index.
HALightState ha_client_light(size_t index)
{
    if (index >= gLightCount) {
        return {};
    }
    return gLights[index];
}

// Returns the average brightness percentage across tracked lights.
int ha_client_area_brightness_percent()
{
    if (gLightCount == 0) {
        return 0;
    }

    int sum = 0;
    size_t connectedLightCount = 0;
    for (size_t i = 0; i < gLightCount; ++i) {
        if (!gLights[i].isAvailable) {
            continue;
        }
        sum += gLights[i].brightnessPercent;
        ++connectedLightCount;
    }
    if (connectedLightCount == 0) {
        return 0;
    }
    return sum / static_cast<int>(connectedLightCount);
}

// Returns true when any tracked light in the area is on.
bool ha_client_area_is_on()
{
    for (size_t i = 0; i < gLightCount; ++i) {
        if (gLights[i].isAvailable && gLights[i].isOn) {
            return true;
        }
    }
    return false;
}

// Returns true when any tracked light supports RGB-style color control.
bool ha_client_area_supports_color()
{
    for (size_t i = 0; i < gLightCount; ++i) {
        if (gLights[i].isAvailable && gLights[i].supportsColor) {
            return true;
        }
    }
    return false;
}

// Returns true when any tracked light supports color temperature control.
bool ha_client_area_supports_color_temp()
{
    for (size_t i = 0; i < gLightCount; ++i) {
        if (gLights[i].isAvailable && gLights[i].supportsColorTemp) {
            return true;
        }
    }
    return false;
}

// Returns the average room color for the outer brightness arc.
uint16_t ha_client_area_arc_color()
{
    uint32_t red = 0;
    uint32_t green = 0;
    uint32_t blue = 0;
    size_t colorLightCount = 0;

    for (size_t i = 0; i < gLightCount; ++i) {
        if (!gLights[i].isAvailable || !gLights[i].isOn || !gLights[i].supportsColor) {
            continue;
        }
        red += gLights[i].red;
        green += gLights[i].green;
        blue += gLights[i].blue;
        ++colorLightCount;
    }

    if (colorLightCount == 0) {
        return 0xFEC0;
    }

    return rgb888To565(static_cast<uint8_t>(red / colorLightCount),
                       static_cast<uint8_t>(green / colorLightCount),
                       static_cast<uint8_t>(blue / colorLightCount));
}

// Returns the average room RGB color for seeding the picker and arc.
HARgbColor ha_client_area_rgb_color()
{
    HARgbColor color = {255, 192, 0, false};
    uint32_t red = 0;
    uint32_t green = 0;
    uint32_t blue = 0;
    size_t colorLightCount = 0;

    for (size_t i = 0; i < gLightCount; ++i) {
        if (!gLights[i].isAvailable || !gLights[i].isOn || !gLights[i].supportsColor) {
            continue;
        }
        red += gLights[i].red;
        green += gLights[i].green;
        blue += gLights[i].blue;
        ++colorLightCount;
    }

    if (colorLightCount == 0) {
        return color;
    }

    color.red = static_cast<uint8_t>(red / colorLightCount);
    color.green = static_cast<uint8_t>(green / colorLightCount);
    color.blue = static_cast<uint8_t>(blue / colorLightCount);
    color.valid = true;
    return color;
}

// Returns the average area white temperature and the widest supported kelvin range.
HAWhiteTemperature ha_client_area_white_temperature()
{
    HAWhiteTemperature whiteTemperature = {0, kDefaultMinColorTempKelvin, kDefaultMaxColorTempKelvin, false};
    uint32_t kelvinSum = 0;
    uint16_t minKelvin = 0;
    uint16_t maxKelvin = 0;
    size_t colorTempLightCount = 0;

    for (size_t i = 0; i < gLightCount; ++i) {
        if (!gLights[i].isAvailable || !gLights[i].supportsColorTemp) {
            continue;
        }

        const uint16_t lightMinKelvin = gLights[i].minColorTempKelvin != 0 ? gLights[i].minColorTempKelvin : kDefaultMinColorTempKelvin;
        const uint16_t lightMaxKelvin = gLights[i].maxColorTempKelvin != 0 ? gLights[i].maxColorTempKelvin : kDefaultMaxColorTempKelvin;
    minKelvin = minKelvin == 0 ? lightMinKelvin : max(minKelvin, lightMinKelvin);
    maxKelvin = maxKelvin == 0 ? lightMaxKelvin : min(maxKelvin, lightMaxKelvin);

        const uint16_t lightKelvin = gLights[i].colorTempKelvin != 0
            ? gLights[i].colorTempKelvin
            : static_cast<uint16_t>((lightMinKelvin + lightMaxKelvin) / 2);
        kelvinSum += lightKelvin;
        ++colorTempLightCount;
    }

    if (colorTempLightCount == 0) {
        return whiteTemperature;
    }

    whiteTemperature.kelvin = static_cast<uint16_t>(kelvinSum / colorTempLightCount);
    whiteTemperature.minKelvin = minKelvin != 0 ? minKelvin : kDefaultMinColorTempKelvin;
    whiteTemperature.maxKelvin = maxKelvin != 0 ? maxKelvin : kDefaultMaxColorTempKelvin;
    if (whiteTemperature.minKelvin > whiteTemperature.maxKelvin) {
        whiteTemperature.minKelvin = kDefaultMinColorTempKelvin;
        whiteTemperature.maxKelvin = kDefaultMaxColorTempKelvin;
    }
    whiteTemperature.kelvin = clampKelvinToRange(whiteTemperature.kelvin, whiteTemperature.minKelvin, whiteTemperature.maxKelvin);
    whiteTemperature.valid = true;
    return whiteTemperature;
}

// Returns whether the selected area currently has a temperature reading.
bool ha_client_has_temperature()
{
    return gTemperatureValid;
}

// Returns the selected area's cached temperature value.
float ha_client_temperature_c()
{
    return gTemperatureC;
}

// Returns whether a valid sun state has been fetched from Home Assistant.
bool ha_client_has_sun_state()
{
    return gSunValid;
}

// Returns true when Home Assistant reports the sun is below the horizon.
bool ha_client_sun_is_down()
{
    return gSunValid && gSunDown;
}

// Sends a grouped brightness update for every light in the selected area.
bool ha_client_set_area_brightness_percent(int percent)
{
    if (!gAuthenticated || !selectedAreaAvailable()) {
        return false;
    }

    const int clamped = constrain(percent, 0, 100);

    StaticJsonDocument<384> doc;
    doc["id"] = nextMessageId();
    doc["type"] = "call_service";
    doc["domain"] = "light";
    doc["service"] = "turn_on";
    JsonObject target = doc["target"].to<JsonObject>();
    JsonArray areas = target["area_id"].to<JsonArray>();
    areas.add(gAreas[gSelectedAreaIndex].areaId);
    JsonObject serviceData = doc["service_data"].to<JsonObject>();
    serviceData["brightness_pct"] = clamped;
    sendJson(doc);
    beginLocalOverrideWindow();

    for (size_t i = 0; i < gLightCount; ++i) {
        gLights[i].brightnessPercent = clamped;
        gLights[i].isOn = clamped > 0;
    }
    gStatus = "Brightness updated";
    return true;
}

// Turns the selected area on, optionally restoring a specific brightness.
bool ha_client_turn_area_on(int brightnessPercent)
{
    if (!gAuthenticated || !selectedAreaAvailable()) {
        return false;
    }

    StaticJsonDocument<384> doc;
    doc["id"] = nextMessageId();
    doc["type"] = "call_service";
    doc["domain"] = "light";
    doc["service"] = "turn_on";
    JsonObject target = doc["target"].to<JsonObject>();
    JsonArray areas = target["area_id"].to<JsonArray>();
    areas.add(gAreas[gSelectedAreaIndex].areaId);
    if (brightnessPercent >= 0) {
        JsonObject serviceData = doc["service_data"].to<JsonObject>();
        serviceData["brightness_pct"] = constrain(brightnessPercent, 0, 100);
    }
    sendJson(doc);
    beginLocalOverrideWindow();

    const int appliedBrightness = brightnessPercent >= 0 ? constrain(brightnessPercent, 0, 100) : 100;
    for (size_t i = 0; i < gLightCount; ++i) {
        gLights[i].brightnessPercent = appliedBrightness;
        gLights[i].isOn = true;
    }
    gStatus = "Area on";
    return true;
}

// Turns every tracked light in the selected area off.
bool ha_client_turn_area_off()
{
    if (!gAuthenticated || !selectedAreaAvailable()) {
        return false;
    }

    StaticJsonDocument<320> doc;
    doc["id"] = nextMessageId();
    doc["type"] = "call_service";
    doc["domain"] = "light";
    doc["service"] = "turn_off";
    JsonObject target = doc["target"].to<JsonObject>();
    JsonArray areas = target["area_id"].to<JsonArray>();
    areas.add(gAreas[gSelectedAreaIndex].areaId);
    sendJson(doc);
    beginLocalOverrideWindow();

    for (size_t i = 0; i < gLightCount; ++i) {
        gLights[i].brightnessPercent = 0;
        gLights[i].isOn = false;
    }
    gStatus = "Area off";
    return true;
}

// Applies a warm candle-style preset to the selected area.
bool ha_client_set_area_candle_mode(int brightnessPercent)
{
    if (!gAuthenticated || !selectedAreaAvailable()) {
        return false;
    }

    const int clampedBrightness = brightnessPercent >= 0 ? constrain(brightnessPercent, 0, 100) : 35;

    StaticJsonDocument<448> doc;
    doc["id"] = nextMessageId();
    doc["type"] = "call_service";
    doc["domain"] = "light";
    doc["service"] = "turn_on";
    JsonObject target = doc["target"].to<JsonObject>();
    if (appendTargetLightEntityIds(target, LightTargetCapability::ColorTemp) == 0) {
        return false;
    }
    JsonObject serviceData = doc["service_data"].to<JsonObject>();
    serviceData["brightness_pct"] = clampedBrightness;
    serviceData["color_temp_kelvin"] = 2000;
    sendJson(doc);
    beginLocalOverrideWindow();

    for (size_t i = 0; i < gLightCount; ++i) {
        if (!gLights[i].supportsColorTemp) {
            continue;
        }
        gLights[i].brightnessPercent = clampedBrightness;
        gLights[i].isOn = true;
        gLights[i].colorTempKelvin = clampKelvinToRange(2000, gLights[i].minColorTempKelvin, gLights[i].maxColorTempKelvin);
    }
    gStatus = "Candle mode";
    return true;
}

// Applies an RGB color to all color-capable lights in the selected area.
bool ha_client_set_area_rgb_color(uint8_t red, uint8_t green, uint8_t blue, int brightnessPercent)
{
    if (!gAuthenticated || !selectedAreaAvailable()) {
        return false;
    }

    const int clampedBrightness = brightnessPercent >= 0 ? constrain(brightnessPercent, 0, 100) : max(1, ha_client_area_brightness_percent());

    StaticJsonDocument<448> doc;
    doc["id"] = nextMessageId();
    doc["type"] = "call_service";
    doc["domain"] = "light";
    doc["service"] = "turn_on";
    JsonObject target = doc["target"].to<JsonObject>();
    if (appendTargetLightEntityIds(target, LightTargetCapability::Color) == 0) {
        return false;
    }
    JsonObject serviceData = doc["service_data"].to<JsonObject>();
    serviceData["brightness_pct"] = clampedBrightness;
    JsonArray rgbColor = serviceData["rgb_color"].to<JsonArray>();
    rgbColor.add(red);
    rgbColor.add(green);
    rgbColor.add(blue);
    sendJson(doc);
    beginLocalOverrideWindow();

    for (size_t i = 0; i < gLightCount; ++i) {
        if (gLights[i].supportsColor) {
            gLights[i].brightnessPercent = clampedBrightness;
            gLights[i].isOn = true;
            gLights[i].red = red;
            gLights[i].green = green;
            gLights[i].blue = blue;
        }
    }
    gStatus = "RGB updated";
    return true;
}

// Applies a white temperature in kelvin to all color-temperature capable lights in the selected area.
bool ha_client_set_area_color_temp_kelvin(uint16_t kelvin, int brightnessPercent)
{
    if (!gAuthenticated || !selectedAreaAvailable()) {
        return false;
    }

    const HAWhiteTemperature areaWhiteTemperature = ha_client_area_white_temperature();
    const uint16_t minKelvin = areaWhiteTemperature.valid ? areaWhiteTemperature.minKelvin : kDefaultMinColorTempKelvin;
    const uint16_t maxKelvin = areaWhiteTemperature.valid ? areaWhiteTemperature.maxKelvin : kDefaultMaxColorTempKelvin;
    const uint16_t clampedKelvin = clampKelvinToRange(kelvin, minKelvin, maxKelvin);
    const int clampedBrightness = brightnessPercent >= 0 ? constrain(brightnessPercent, 0, 100) : max(1, ha_client_area_brightness_percent());

    StaticJsonDocument<448> doc;
    doc["id"] = nextMessageId();
    doc["type"] = "call_service";
    doc["domain"] = "light";
    doc["service"] = "turn_on";
    JsonObject target = doc["target"].to<JsonObject>();
    if (appendTargetLightEntityIds(target, LightTargetCapability::ColorTemp) == 0) {
        return false;
    }
    JsonObject serviceData = doc["service_data"].to<JsonObject>();
    serviceData["brightness_pct"] = clampedBrightness;
    serviceData["color_temp_kelvin"] = clampedKelvin;
    sendJson(doc);
    beginLocalOverrideWindow();

    for (size_t i = 0; i < gLightCount; ++i) {
        if (gLights[i].supportsColorTemp) {
            gLights[i].brightnessPercent = clampedBrightness;
            gLights[i].isOn = true;
            const uint16_t lightMinKelvin = gLights[i].minColorTempKelvin != 0 ? gLights[i].minColorTempKelvin : minKelvin;
            const uint16_t lightMaxKelvin = gLights[i].maxColorTempKelvin != 0 ? gLights[i].maxColorTempKelvin : maxKelvin;
            gLights[i].colorTempKelvin = clampKelvinToRange(clampedKelvin, lightMinKelvin, lightMaxKelvin);
        }
    }
    gStatus = "White temperature updated";
    return true;
}
