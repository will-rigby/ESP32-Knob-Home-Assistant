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
float gTemperatureC = 0.0f;
unsigned long gLastConnectAttemptMs = 0;
unsigned long gLastRefreshMs = 0;
unsigned long gLastWifiBeginMs = 0;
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

int findLightIndexByEntityId(const String &entityId);
void updateLightFromState(HALightState &light, JsonObjectConst state);
void updateTemperatureFromState(const String &entityId, JsonObjectConst state);

bool hasPlaceholder(const char *value)
{
    return String(value).startsWith("YOUR_");
}

void clearAreas()
{
    for (size_t i = 0; i < kMaxAreas; ++i) {
        gAreas[i] = {};
    }
    gAreaCount = 0;
}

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

void sendJson(const JsonDocument &doc)
{
    String payload;
    serializeJson(doc, payload);
    gClient.send(payload);
}

bool selectedAreaAvailable()
{
    return gHaveAreaSelection && gSelectedAreaIndex < gAreaCount && gAreas[gSelectedAreaIndex].valid;
}

uint32_t nextMessageId()
{
    return gNextMessageId++;
}

String makeBaseUrl()
{
    String url = HA_USE_SSL ? "https://" : "http://";
    url += HA_HOST;
    url += ":";
    url += String(HA_PORT);
    return url;
}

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

void updateReadyStatus()
{
    gReady = selectedAreaAvailable() && gLightCount > 0;
    gStatus = gReady ? "Area ready" : "Area has no light state";
}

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

    updateReadyStatus();
}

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
        doc["type"] = "subscribe_events";
        doc["event_type"] = "state_changed";
    }
    sendJson(doc);
    gStatus = gUseTriggerSubscription ? "Subscribing filtered state" : "Subscribing state_changed";
}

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

int findLightIndexByEntityId(const String &entityId)
{
    for (size_t i = 0; i < gLightCount; ++i) {
        if (gLights[i].entityId == entityId) {
            return static_cast<int>(i);
        }
    }
    return -1;
}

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

uint16_t rgb888To565(uint8_t red, uint8_t green, uint8_t blue)
{
    return static_cast<uint16_t>(((red & 0xF8) << 8) | ((green & 0xFC) << 3) | (blue >> 3));
}

void updateLightFromState(HALightState &light, JsonObjectConst state)
{
    const char *friendlyName = state["attributes"]["friendly_name"];
    if (friendlyName != nullptr) {
        light.name = friendlyName;
    }

    const char *haState = state["state"];
    light.isOn = haState != nullptr && String(haState) == "on";

    if (state["attributes"]["brightness"].is<int>()) {
        const int brightness = state["attributes"]["brightness"].as<int>();
        light.brightnessPercent = constrain(map(brightness, 0, 255, 0, 100), 0, 100);
    } else {
        light.brightnessPercent = light.isOn ? 100 : 0;
    }

    light.supportsColor = lightSupportsColorModes(state["attributes"]["supported_color_modes"]);
    light.supportsColorTemp = lightSupportsColorModes(state["attributes"]["supported_color_modes"]) ||
                              lightSupportsColorTempModes(state["attributes"]["supported_color_modes"]);

    JsonArrayConst rgbColor = state["attributes"]["rgb_color"].as<JsonArrayConst>();
    if (!rgbColor.isNull() && rgbColor.size() >= 3) {
        light.red = static_cast<uint8_t>(rgbColor[0].as<int>());
        light.green = static_cast<uint8_t>(rgbColor[1].as<int>());
        light.blue = static_cast<uint8_t>(rgbColor[2].as<int>());
    }
}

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
        light.valid = true;
    }

    requestStateChangedSubscription();
    gStatus = gLightCount > 0 ? "Area lights loaded" : "No lights found in area";
    requestStates();
}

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

}  // namespace

bool ha_client_begin()
{
    clearAreas();
    clearLights();
    gAuthenticated = false;
    gReady = false;
    gHaveAreaSelection = false;
    gTemperatureValid = false;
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

    if (!gWsConfigured) {
        gClient.onMessage(handleMessage);
        gClient.onEvent(handleEvent);
        gWsConfigured = true;
    }

    gStatus = "HA client ready";
    return true;
}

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

bool ha_client_ready()
{
    return gReady;
}

const char *ha_client_status()
{
    return gStatus.c_str();
}

size_t ha_client_area_count()
{
    return gAreaCount;
}

HAAreaState ha_client_area(size_t index)
{
    if (index >= gAreaCount) {
        return {};
    }
    return gAreas[index];
}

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

size_t ha_client_selected_area_index()
{
    return gSelectedAreaIndex;
}

String ha_client_selected_area_name()
{
    return selectedAreaAvailable() ? gAreas[gSelectedAreaIndex].name : String("Area");
}

String ha_client_selected_area_id()
{
    return selectedAreaAvailable() ? gAreas[gSelectedAreaIndex].areaId : String();
}

size_t ha_client_light_count()
{
    return gLightCount;
}

HALightState ha_client_light(size_t index)
{
    if (index >= gLightCount) {
        return {};
    }
    return gLights[index];
}

int ha_client_area_brightness_percent()
{
    if (gLightCount == 0) {
        return 0;
    }

    int sum = 0;
    for (size_t i = 0; i < gLightCount; ++i) {
        sum += gLights[i].brightnessPercent;
    }
    return sum / static_cast<int>(gLightCount);
}

bool ha_client_area_is_on()
{
    for (size_t i = 0; i < gLightCount; ++i) {
        if (gLights[i].isOn) {
            return true;
        }
    }
    return false;
}

bool ha_client_area_supports_color()
{
    for (size_t i = 0; i < gLightCount; ++i) {
        if (gLights[i].supportsColor) {
            return true;
        }
    }
    return false;
}

bool ha_client_area_supports_color_temp()
{
    for (size_t i = 0; i < gLightCount; ++i) {
        if (gLights[i].supportsColorTemp) {
            return true;
        }
    }
    return false;
}

uint16_t ha_client_area_arc_color()
{
    uint32_t red = 0;
    uint32_t green = 0;
    uint32_t blue = 0;
    size_t colorLightCount = 0;

    for (size_t i = 0; i < gLightCount; ++i) {
        if (!gLights[i].isOn || !gLights[i].supportsColor) {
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

HARgbColor ha_client_area_rgb_color()
{
    HARgbColor color = {255, 192, 0, false};
    uint32_t red = 0;
    uint32_t green = 0;
    uint32_t blue = 0;
    size_t colorLightCount = 0;

    for (size_t i = 0; i < gLightCount; ++i) {
        if (!gLights[i].isOn || !gLights[i].supportsColor) {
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

bool ha_client_has_temperature()
{
    return gTemperatureValid;
}

float ha_client_temperature_c()
{
    return gTemperatureC;
}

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

    for (size_t i = 0; i < gLightCount; ++i) {
        gLights[i].brightnessPercent = clamped;
        gLights[i].isOn = clamped > 0;
    }
    gStatus = "Brightness updated";
    return true;
}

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

    const int appliedBrightness = brightnessPercent >= 0 ? constrain(brightnessPercent, 0, 100) : 100;
    for (size_t i = 0; i < gLightCount; ++i) {
        gLights[i].brightnessPercent = appliedBrightness;
        gLights[i].isOn = true;
    }
    gStatus = "Area on";
    return true;
}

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

    for (size_t i = 0; i < gLightCount; ++i) {
        gLights[i].brightnessPercent = 0;
        gLights[i].isOn = false;
    }
    gStatus = "Area off";
    return true;
}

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
    JsonArray areas = target["area_id"].to<JsonArray>();
    areas.add(gAreas[gSelectedAreaIndex].areaId);
    JsonObject serviceData = doc["service_data"].to<JsonObject>();
    serviceData["brightness_pct"] = clampedBrightness;
    serviceData["color_temp_kelvin"] = 2000;
    sendJson(doc);

    for (size_t i = 0; i < gLightCount; ++i) {
        gLights[i].brightnessPercent = clampedBrightness;
        gLights[i].isOn = true;
        gLights[i].red = 255;
        gLights[i].green = 191;
        gLights[i].blue = 64;
    }
    gStatus = "Candle mode";
    return true;
}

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
    JsonArray areas = target["area_id"].to<JsonArray>();
    areas.add(gAreas[gSelectedAreaIndex].areaId);
    JsonObject serviceData = doc["service_data"].to<JsonObject>();
    serviceData["brightness_pct"] = clampedBrightness;
    JsonArray rgbColor = serviceData["rgb_color"].to<JsonArray>();
    rgbColor.add(red);
    rgbColor.add(green);
    rgbColor.add(blue);
    sendJson(doc);

    for (size_t i = 0; i < gLightCount; ++i) {
        gLights[i].brightnessPercent = clampedBrightness;
        gLights[i].isOn = true;
        if (gLights[i].supportsColor) {
            gLights[i].red = red;
            gLights[i].green = green;
            gLights[i].blue = blue;
        }
    }
    gStatus = "RGB updated";
    return true;
}
