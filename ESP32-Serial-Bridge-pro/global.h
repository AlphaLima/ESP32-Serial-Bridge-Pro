#ifndef GLOBAL_H
#define GLOBAL_H

#define VERSION "1.09"
/* Version history
 *  V0.01   22.11.2017  First ESP32 port
 */

#define mls_ (1)
#define sek_ (1000*mls_)
#define min_ (60*sek_)
#define hour_ (60*min_)
#define APRS_BEACON_INTERVAL  (1*min_)
#define CALIB_INTERVAL        (15*min_)
#define LOADMEASURE_INTERVALL (20*sek_)
#define WIFI_CHECK_INTERVALL  (30*min_)




//website
bool bLoginEnable = false;
String login_username = "admin";
String login_password = "admin";


// Receiver
String receiverName = "LK8000";


bool openAP = true;
bool connectFailed=false;


// Default password for firmware updates over WiFi (web page and Arduino IDE).
// It can be set on the web page (tab "Update") and is then stored on the device.
// Empty: the update on the web page is disabled, Arduino OTA works without password.
#define OTA_PASSWORD ""
String otaPassword = OTA_PASSWORD;

// Debugging
// COM0 is a bridged device port: debug text is only written if debug is true
const bool debug = false;
bool bSioDebugRun = debug;
bool bSioDebugInit = debug;
bool bSioDebugError = debug;

class NullPrint : public Print {
  public:
    size_t write(uint8_t) override { return 1; }
    size_t write(const uint8_t*, size_t n) override { return n; }
};
NullPrint nullPrint;
Print& Log = debug ? static_cast<Print&>(Serial) : static_cast<Print&>(nullPrint);
String WiFiClientState = "";

// Webserver
AsyncWebServer server(80);
//Settings storage
Preferences preferences;

// WiFi AP
String AP_pw = "Flightcomputer";
// WiFi Client
String WiFi_ssid;
String WiFi_pw;
int iWiFiSearchTime = 20;//sec
int iWiFiTxPower = 20;






#endif


