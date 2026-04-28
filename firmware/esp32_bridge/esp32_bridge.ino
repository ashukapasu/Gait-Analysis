/*
 * ============================================================
 *  Gait Analysis System — ESP32-C3 Bridge Firmware
 *  Version: 1.0  |  April 2026
 * ============================================================
 *
 *  Role: Receive JSON packets from Teensy via UART,
 *        broadcast to Python UI via WebSocket over WiFi.
 *
 *  UART from Teensy:
 *    GPIO20 (RX) ← Teensy Pin1 (TX1)  @ 460800 baud
 *    GPIO21 (TX) → Teensy Pin0 (RX1)
 *
 *  WiFi Access Point:
 *    SSID     : GaitAnalysis
 *    Password : gait1234
 *    IP       : 192.168.4.1
 *    WS Port  : 81
 *
 *  USB Serial debug: 115200 baud
 *
 *  Required Libraries (Arduino Library Manager):
 *    - WebSockets by Markus Sattler (arduinoWebSockets)
 *
 *  WebSocket Message Protocol:
 *    ESP32 → Client : raw JSON packet from Teensy (forwarded as-is)
 *    Client → ESP32 : single-char commands ('c'=calibrate, 's'=status)
 *                     forwarded to Teensy over UART
 * ============================================================
 */

#include <WiFi.h>
#include <WebSocketsServer.h>

// ─────────────────────────────────────────────────────────────
//  Configuration
// ─────────────────────────────────────────────────────────────
#define WIFI_SSID        "Ashukapasu"
#define WIFI_PASSWORD    "123456789"
#define WS_PORT          81

#define UART_BAUD        460800
#define USB_SERIAL_BAUD  115200

#define UART_RX_PIN      20    // ← Teensy TX1 (Pin 1)
#define UART_TX_PIN      21    // → Teensy RX1 (Pin 0)

// Packet buffer — max JSON packet size from Teensy
#define PACKET_BUF_SIZE  1200
#define DEBUG_EVERY_N    5     // Echo to USB Serial every 5th packet

// ─────────────────────────────────────────────────────────────
//  Globals
// ─────────────────────────────────────────────────────────────
WebSocketsServer wsServer(WS_PORT);

char     packetBuf[PACKET_BUF_SIZE];
int      packetPos    = 0;
bool     inPacket     = false;
int      braceDepth   = 0;
uint32_t packetCount  = 0;
uint8_t  clientCount  = 0;


// ═════════════════════════════════════════════════════════════
//  WebSocket Event Handler
// ═════════════════════════════════════════════════════════════

void onWebSocketEvent(uint8_t clientId, WStype_t type,
                      uint8_t* payload, size_t length) {
  switch (type) {

    case WStype_CONNECTED:
      clientCount++;
      Serial.printf("[ESP32] Client connected: %s  (total: %d)\n",
                    wsServer.remoteIP(clientId).toString().c_str(), clientCount);
      // Send a hello so Python knows it's a gait analysis stream
      wsServer.sendTXT(clientId, "{\"evt\":\"HELLO\",\"device\":\"ESP32-C3-GaitBridge\"}");
      break;

    case WStype_DISCONNECTED:
      if (clientCount > 0) clientCount--;
      Serial.printf("[ESP32] Client disconnected  (remaining: %d)\n", clientCount);
      break;

    case WStype_TEXT:
      // Forward commands from Python UI to Teensy
      if (length > 0) {
        char cmd = (char)payload[0];
        Serial.printf("[ESP32] CMD from client → Teensy: '%c'\n", cmd);
        Serial1.write(cmd);  // Forward to Teensy
      }
      break;

    case WStype_ERROR:
      Serial.printf("[ESP32] WebSocket error on client %d\n", clientId);
      break;

    default:
      break;
  }
}


// ═════════════════════════════════════════════════════════════
//  JSON Packet Parser (from UART stream)
// ═════════════════════════════════════════════════════════════

// Parse incoming UART byte stream into complete JSON objects.
// Packets are delimited by matching { } braces.
// Returns true and fills packetBuf when a complete packet is ready.

bool parseUartByte(char c) {
  if (c == '{') {
    if (!inPacket) {
      // Start of new packet
      inPacket    = true;
      braceDepth  = 0;
      packetPos   = 0;
    }
    braceDepth++;
  }

  if (inPacket) {
    if (packetPos < PACKET_BUF_SIZE - 1) {
      packetBuf[packetPos++] = c;
    } else {
      // Buffer overflow — drop this packet
      Serial.println(F("[ESP32] UART buffer overflow — packet dropped"));
      inPacket  = false;
      packetPos = 0;
      braceDepth = 0;
      return false;
    }

    if (c == '}') {
      braceDepth--;
      if (braceDepth == 0) {
        packetBuf[packetPos] = '\0';
        inPacket  = false;
        packetPos = 0;
        return true;  // Complete packet ready in packetBuf
      }
    }
  }
  return false;
}


// ═════════════════════════════════════════════════════════════
//  Basic JSON Validation
// ═════════════════════════════════════════════════════════════

bool isValidJson(const char* str) {
  // Minimal check: starts with '{' and ends with '}'
  // and contains at least the "t" timestamp field
  size_t len = strlen(str);
  if (len < 5) return false;
  if (str[0] != '{') return false;
  if (str[len - 1] != '}') return false;
  if (strstr(str, "\"t\":") == nullptr) return false;
  return true;
}


// ═════════════════════════════════════════════════════════════
//  SETUP
// ═════════════════════════════════════════════════════════════

void setup() {
  // USB Serial — debug
  Serial.begin(USB_SERIAL_BAUD);
  delay(500);
  Serial.println(F(""));
  Serial.println(F("[ESP32] ════════════════════════════════════"));
  Serial.println(F("[ESP32]  Gait Analysis — ESP32-C3 Bridge"));
  Serial.println(F("[ESP32] ════════════════════════════════════"));

  // UART to Teensy
  Serial1.begin(UART_BAUD, SERIAL_8N1, UART_RX_PIN, UART_TX_PIN);
  Serial.printf("[ESP32] Serial1 (UART ← Teensy) @ %d baud  RX=GPIO%d TX=GPIO%d\n",
                UART_BAUD, UART_RX_PIN, UART_TX_PIN);

  // WiFi Access Point
  Serial.print(F("[ESP32] Starting WiFi AP... "));
  WiFi.softAP(WIFI_SSID, WIFI_PASSWORD);
  delay(200);
  Serial.println(F("OK"));
  Serial.printf("[ESP32] SSID: %s  IP: %s\n",
                WIFI_SSID, WiFi.softAPIP().toString().c_str());

  // WebSocket Server
  wsServer.begin();
  wsServer.onEvent(onWebSocketEvent);
  Serial.printf("[ESP32] WebSocket server started on port %d\n", WS_PORT);
  Serial.println(F("[ESP32] Waiting for Teensy data and Python client..."));
  Serial.println(F("[ESP32] ────────────────────────────────────"));
}


// ═════════════════════════════════════════════════════════════
//  MAIN LOOP
// ═════════════════════════════════════════════════════════════

void loop() {
  // Handle WebSocket events (connect, disconnect, messages)
  wsServer.loop();

  // Read UART bytes from Teensy and parse into JSON packets
  while (Serial1.available()) {
    char c = (char)Serial1.read();

    if (parseUartByte(c)) {
      packetCount++;

      // Validate before forwarding
      if (!isValidJson(packetBuf)) {
        Serial.println(F("[ESP32] Bad JSON — packet dropped"));
        continue;
      }

      // Broadcast to all WebSocket clients
      wsServer.broadcastTXT(packetBuf);

      // Debug echo to USB Serial (throttled)
      if (packetCount % DEBUG_EVERY_N == 0) {
        // Print a truncated version to keep USB Serial readable
        char preview[80];
        strncpy(preview, packetBuf, 79);
        preview[79] = '\0';
        Serial.printf("[ESP32] RX #%lu: %.79s...\n", packetCount, preview);
        if (clientCount > 0) {
          Serial.printf("[ESP32] TX → WebSocket client(s): OK  (%d connected)\n", clientCount);
        } else {
          Serial.println(F("[ESP32] TX → (no clients connected)"));
        }
      }
    }
  }
}
