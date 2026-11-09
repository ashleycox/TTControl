/*
 * TT Control, advanced sinusoidal control of multi-phase turntable motors
 * Created by Ashley Cox at The Blind Man's Workshop
 * https://theblindmansworkshop.com
 * No part of this code may be used or reproduced for commercial purposes without written permission and contractual agreement
 * All external libraries and frameworks are the property of their respective authors and governed by their respective licenses
 */

#ifndef WEB_INTERFACE_H
#define WEB_INTERFACE_H

#include <Arduino.h>
#include "config.h"

#if NETWORK_ENABLE
#include <WebServer.h>
#include <ArduinoJson.h>

// Prevent a client on one Wi-Fi interface from reaching the other interface's
// address through lwIP's weak host routing.
class ControlRoomListener : public WiFiServer {
public:
    using WiFiServer::WiFiServer;

    void begin();
    void begin(uint16_t port);

private:
    static err_t acceptOnLocalInterface(void* listener, tcp_pcb* client, err_t error);
};

class ControlRoomServer : public WebServerTemplate<ControlRoomListener> {
public:
    using WebServerTemplate<ControlRoomListener>::WebServerTemplate;

    int takeBodyLength();
};
#endif

// Browser-facing control surface. The class serves the embedded HTML app, setup page, JSON APIs, status event stream, and PIN-gated write actions.
class WebInterface {
public:
    WebInterface();

    void begin();
    void update();
    bool isStarted() const;

private:
#if NETWORK_ENABLE
    ControlRoomServer _server;
    bool _started;

    // Single-session write token issued after a valid web PIN. It is intentionally short-lived and stored only in RAM.
    char _authToken[17];
    uint32_t _authExpiresMs;
    uint32_t _authBlockedUntilMs;
    uint8_t _authFailedAttempts;
    char _authPin[NETWORK_WEB_PIN_MAX + 1];

    char* _rawBody;
    size_t _rawBodyLength;
    int _rawBodyError;

    void setupRoutes();
    void sendJson(int code, JsonDocument& doc);
    void sendStaticHtml(PGM_P content, size_t contentLength);
    void addCommonSecurityHeaders();
    void sendError(int code, const char* message);
    bool parseBody(JsonDocument& doc);
    void handleRawBody();
    void releaseRawBody();
    bool isOpenSetupRequest();
    bool rejectOpenSetupAccess();
    bool rejectCrossOriginWrite();
    bool isLocalBrowserHost(const String& host);
    bool hasWriteAccess(bool refreshExpiry = false);
    bool requireWriteAccess();
    void clearAuthToken();
    void issueAuthToken();
    void streamStatus(Print& out);
    void populateStatus(JsonDocument& doc);

    void handleRoot();
    void handleSetupRoot();
    void handleAuthGet();
    void handleAuthPost();
    void handlePreferencesGet();
    void handlePreferencesPost();
    void handleSchemaGet();
    void handleStatus();
    void handleEventsGet();
    void handleSettingsGet();
    void handleSettingsPost();
    void handleControl();
    void handleNetworkGet(bool restarting = false);
    void handleNetworkPost();
    void handleNetworkScan();
    void handleDiagnosticsGet();
    void handlePresetsGet();
    void handlePresetPost();
    void handleErrorsGet();
    void handleErrorsPost();
    void handleNotFound();
#else
    bool _started;
#endif
};

extern WebInterface webInterface;

#endif // WEB_INTERFACE_H
