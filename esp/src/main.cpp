// onechip-esp: ESP-01S bridge firmware for the OneChipBook-12.
//
// The OneChipBook's ESP-01S header wires the module's UART to the FPGA (schematic p.17):
//   FPGA pin 236 (net USBN1)  ->  ESP RXD (GPIO3)
//   FPGA pin 237 (net USBP1)  <-  ESP TXD (GPIO1)
// This firmware exposes that UART as a raw, binary-safe TCP socket on port 2323, so a host on
// the LAN can talk to the FPGA over Wi-Fi. It adds nothing to the byte stream. Framing,
// multiplexing and error checking belong to the FPGA and host ends.
//
//   Firmware updates:  ArduinoOTA (PlatformIO "espota") or HTTP POST to /update
//   Status:            GET /            (plain text)
//   UART baud:         GET /baud        GET /baud?set=N   (needs auth, persisted in flash)
//   Reboot:            GET /reboot      (needs auth)
//
// Deliberate choices that look odd:
//  - Serial carries only bridge data, plus ONE banner line once Wi-Fi is up. Serial *is* the
//    data link. The banner shows you the IP while the module sits in a USB dongle. The FPGA
//    end must ignore it, along with the ROM's 74880-baud boot output on every reset.
//  - The LED is GPIO2. On the ESP-01S, GPIO1 is UART TX, so blinking it would send garbage
//    down the link.
//  - A new TCP client always replaces the old one, so a half-dead socket can never lock you
//    out.
//  - TCP->UART writes never exceed the free space in the UART TX FIFO. The loop never blocks,
//    so Wi-Fi and OTA stay responsive at any baud rate.

#include <Arduino.h>
#include <ESP8266WiFi.h>
#include <ESP8266mDNS.h>
#include <ArduinoOTA.h>
#include <ESP8266WebServer.h>
#include <ESP8266HTTPUpdateServer.h>
#include <EEPROM.h>

#if __has_include("secrets.h")
#include "secrets.h"
#else
#warning "src/secrets.h not found: using placeholder credentials from secrets.h.example"
#include "secrets.h.example"
#endif

static const char     FW_VERSION[]   = "0.1.0";
static const char     HOSTNAME[]     = "onechip-esp";
static const char     HTTP_USER[]    = "admin";
static const uint16_t BRIDGE_PORT    = 2323;
static const uint32_t DEFAULT_BAUD   = 115200;
static const uint32_t MIN_BAUD       = 9600;
static const uint32_t MAX_BAUD       = 3000000;
static const size_t   UART_RX_BUF    = 4096;   // ~44 ms of data at 921600 baud
static const uint8_t  LED_PIN        = 2;      // ESP-01S blue LED, active-low
static const uint32_t STA_TIMEOUT_MS = 30000;  // then also start the fallback AP

// Persisted settings. Change CFG_MAGIC whenever this struct changes.
static const uint32_t CFG_MAGIC = 0x0C880001;
struct Config {
    uint32_t magic;
    uint32_t baud;
};

static WiFiServer              bridgeServer(BRIDGE_PORT);
static WiFiClient              bridgeClient;
static ESP8266WebServer        http(80);
static ESP8266HTTPUpdateServer httpUpdater;

static uint32_t uartBaud        = DEFAULT_BAUD;
static bool     servicesStarted = false;
static bool     apTried         = false;
static bool     apStarted       = false;
static uint32_t lastTrafficMs   = 0;
static uint32_t tcpToUart       = 0;   // byte counters; wrap at 4 GiB
static uint32_t uartToTcp       = 0;
static uint32_t uartDropped     = 0;   // UART bytes that arrived with no client connected
static uint32_t uartOverruns    = 0;
static uint32_t clientsAccepted = 0;
static uint8_t  xfer[1024];

// ------------------------------------------------------------------------------- helpers

static void setLed(bool on) { digitalWrite(LED_PIN, on ? LOW : HIGH); }

static bool validBaud(uint32_t b) { return b >= MIN_BAUD && b <= MAX_BAUD; }

static bool clientUp() { return bridgeClient && bridgeClient.connected(); }

static void loadConfig() {
    EEPROM.begin(sizeof(Config));
    Config c;
    EEPROM.get(0, c);
    uartBaud = (c.magic == CFG_MAGIC && validBaud(c.baud)) ? c.baud : DEFAULT_BAUD;
}

static void saveConfig() {
    Config c = { CFG_MAGIC, uartBaud };
    EEPROM.put(0, c);
    EEPROM.commit();
}

static void startUart() {
    Serial.end();
    Serial.setRxBufferSize(UART_RX_BUF);   // must come before begin()
    Serial.begin(uartBaud);
    Serial.setDebugOutput(false);          // core debug prints would corrupt the link
}

static bool requireAuth() {
    if (http.authenticate(HTTP_USER, OTA_PASS)) return true;
    http.requestAuthentication();
    return false;
}

// -------------------------------------------------------------------------- HTTP handlers

static void handleStatus() {
    String s;
    s.reserve(640);
    s += F("onechip-esp ");        s += FW_VERSION; s += '\n';
    s += F("sta_ip: ");            s += WiFi.isConnected() ? WiFi.localIP().toString() : String('-'); s += '\n';
    s += F("ap: ");                s += apStarted ? WiFi.softAPIP().toString() : String(F("off")); s += '\n';
    s += F("rssi_dbm: ");          s += WiFi.isConnected() ? String(WiFi.RSSI()) : String('-'); s += '\n';
    s += F("uptime_s: ");          s += millis() / 1000; s += '\n';
    s += F("baud: ");              s += uartBaud; s += '\n';
    s += F("client: ");            s += clientUp() ? bridgeClient.remoteIP().toString() : String(F("none")); s += '\n';
    s += F("clients_accepted: ");  s += clientsAccepted; s += '\n';
    s += F("tcp_to_uart: ");       s += tcpToUart; s += '\n';
    s += F("uart_to_tcp: ");       s += uartToTcp; s += '\n';
    s += F("uart_dropped: ");      s += uartDropped; s += F("  (arrived with no client)\n");
    s += F("uart_overruns: ");     s += uartOverruns; s += '\n';
    s += F("free_heap: ");         s += ESP.getFreeHeap(); s += '\n';
    s += F("reset_reason: ");      s += ESP.getResetReason(); s += '\n';
    http.send(200, "text/plain", s);
}

static void handleBaud() {
    if (http.hasArg("set")) {
        if (!requireAuth()) return;
        uint32_t b = strtoul(http.arg("set").c_str(), nullptr, 10);
        if (!validBaud(b)) {
            http.send(400, "text/plain", "baud must be 9600..3000000\n");
            return;
        }
        uartBaud = b;
        saveConfig();
        startUart();
    }
    http.send(200, "text/plain", String(uartBaud) + '\n');
}

static void handleReboot() {
    if (!requireAuth()) return;
    http.send(200, "text/plain", "rebooting\n");
    delay(100);
    ESP.restart();
}

// ------------------------------------------------------------------------------ services

// Runs once, when the module first has an IP (station or fallback AP).
static void startServices() {
    ArduinoOTA.setHostname(HOSTNAME);
    ArduinoOTA.setPassword(OTA_PASS);
    ArduinoOTA.onStart([]() {
        if (bridgeClient) bridgeClient.stop();   // give the update the radio to itself
        setLed(true);
    });
    ArduinoOTA.begin();                          // also starts mDNS as onechip-esp.local
    MDNS.addService("http", "tcp", 80);
    MDNS.addService("onechip", "tcp", BRIDGE_PORT);

    httpUpdater.setup(&http, "/update", HTTP_USER, OTA_PASS);
    http.on("/", handleStatus);
    http.on("/baud", handleBaud);
    http.on("/reboot", handleReboot);
    http.begin();

    bridgeServer.begin();
    bridgeServer.setNoDelay(true);
    servicesStarted = true;

    // The one deliberate Serial message (see the header comment).
    IPAddress ip = WiFi.isConnected() ? WiFi.localIP() : WiFi.softAPIP();
    Serial.printf("\r\nonechip-esp %s ip=%s baud=%u\r\n", FW_VERSION, ip.toString().c_str(),
                  (unsigned)uartBaud);
}

static void serviceWifi() {
    // If the station can't connect (wrong credentials, network down), also bring up an AP
    // so OTA and the status page stay reachable without the dongle. The station keeps retrying.
    if (!apTried && !WiFi.isConnected() && millis() > STA_TIMEOUT_MS) {
        apTried = true;
        WiFi.mode(WIFI_AP_STA);
        apStarted = WiFi.softAP(HOSTNAME, AP_PASS);
    }
    if (!servicesStarted && (WiFi.isConnected() || apStarted)) startServices();
}

static void serviceBridge() {
    // Newest client wins.
    if (bridgeServer.hasClient()) {
        if (bridgeClient) bridgeClient.stop();
        bridgeClient = bridgeServer.accept();
        bridgeClient.setNoDelay(true);
        clientsAccepted++;
    }
    if (bridgeClient && !bridgeClient.connected()) bridgeClient.stop();

    // TCP -> UART: at most what the TX FIFO can take right now, so this never blocks.
    if (clientUp()) {
        size_t n = bridgeClient.available();
        size_t room = (size_t)Serial.availableForWrite();
        if (n > room) n = room;
        if (n > sizeof(xfer)) n = sizeof(xfer);
        if (n) {
            int got = bridgeClient.read(xfer, n);
            if (got > 0) {
                Serial.write(xfer, (size_t)got);
                tcpToUart += (uint32_t)got;
                lastTrafficMs = millis();
            }
        }
    }

    // UART -> TCP. With no client connected the bytes are counted and dropped.
    if (Serial.hasOverrun()) uartOverruns++;
    size_t n = (size_t)Serial.available();
    if (n > sizeof(xfer)) n = sizeof(xfer);
    if (n) {
        int got = Serial.read(xfer, n);
        if (got > 0) {
            if (clientUp()) {
                bridgeClient.write(xfer, (size_t)got);
                uartToTcp += (uint32_t)got;
                lastTrafficMs = millis();
            } else {
                uartDropped += (uint32_t)got;
            }
        }
    }
}

// Fast blink: not on your Wi-Fi.  Short blip every 2 s: ready, no client.
// Mostly on: client connected, and it flickers off with traffic.
static void serviceLed() {
    const uint32_t t = millis();
    bool on;
    if (!WiFi.isConnected())  on = (t / 100) & 1;
    else if (!clientUp())     on = (t % 2000) < 50;
    else                      on = (t - lastTrafficMs) > 40;
    setLed(on);
}

// ---------------------------------------------------------------------------- entry points

void setup() {
    pinMode(LED_PIN, OUTPUT);
    setLed(false);
    loadConfig();
    startUart();

    WiFi.persistent(false);              // don't rewrite the flash credentials on every boot
    WiFi.mode(WIFI_STA);
    WiFi.hostname(HOSTNAME);
    WiFi.setSleepMode(WIFI_NONE_SLEEP);  // modem sleep adds 100+ ms latency spikes
    WiFi.setAutoReconnect(true);
    WiFi.begin(WIFI_SSID, WIFI_PASS);
}

void loop() {
    serviceWifi();
    if (servicesStarted) {
        ArduinoOTA.handle();             // also services mDNS
        http.handleClient();
        serviceBridge();
    }
    serviceLed();
}
