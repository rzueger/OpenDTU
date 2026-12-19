// SPDX-License-Identifier: GPL-2.0-or-later
#pragma once

// PvPush: periodically POSTs per-inverter live data as JSON to an HTTPS
// endpoint. Configured by the LittleFS file /pvpush.json:
//   {"url":"https://<host>/api/pv","key":"<secret>","interval":300}
// Missing/invalid file or empty url/key -> module disabled.

#include <TaskSchedulerDeclarations.h>
#include <WString.h>
#include <cstdint>

class InverterAbstract;

class PvPushClass {
public:
    PvPushClass();
    void init(Scheduler& scheduler);

private:
    void loop();
    void applyLogLevel();
    void readConfig();
    bool buildPayload(InverterAbstract* inv, String& out);
    void post(const String& serial, const String& body);

    Task _loopTask;

    bool _enabled = false;
    String _url;
    String _key;
    uint32_t _intervalS = 300;
    String _lastConfigState; // used to log config state changes only once

    bool _cycleActive = false;
    uint8_t _invPos = 0;
    uint32_t _cycleStartMs = 0;
    bool _heapLogged = false;
};

extern PvPushClass PvPush;
