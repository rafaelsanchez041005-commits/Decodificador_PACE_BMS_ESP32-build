#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>

// ===================================
// CONFIGURACIÓN WI-FI Y BMS REAL
// ===================================
// Credenciales por defecto: solo se usan si Preferences no tiene nada guardado.
const char* WIFI_SSID_DEFAULT = "RASM";
const char* WIFI_PASS_DEFAULT = "12345678";

// Punto de acceso de respaldo cuando no se logra conectar en 15 s.
const char* WIFI_AP_SSID = "PACE_BMS_AP";
const char* WIFI_AP_PASS = "12345678";

Preferences prefs;
String wifiSsid;
String wifiPass;
bool apMode = false;

// false = lee el BMS real por Serial2 (GPIO 16 RX2 / GPIO 17 TX2)
#define USE_TEST_FRAME false

constexpr int RXD2 = 16;
constexpr int TXD2 = 17;

#define MAX_FRAME 350
#define MAX_CELLS 32
#define MAX_TEMPS 16

const char testFrame[] =
  "~2501460010960001100CFC0D0F0D120D040CF80D0A0D110D050CF00D050D120D090CF60CF80D0B0D09060BF70BFB0BF40BFC0BFD0BED0197D075236F03289E00622A30572A302A302A302A3064D13D0000DCC7";

const char solicitudBMS[] = "~20014642E00201FD35";
const unsigned long intervaloSolicitud = 5000;

WebServer server(80);
uint8_t dataInfo[128];

struct BMSData {
  bool valid = false;
  String lastError = "Esperando primera trama del BMS...";
  String rawFrame = "";
  unsigned long lastUpdateMs = 0;

  uint8_t version = 0;
  uint8_t address = 0;
  uint8_t cid1 = 0;
  uint8_t rtn = 0;
  uint8_t packCount = 0;

  uint8_t cellCount = 0;
  float cellVoltage[MAX_CELLS] = {0};
  float minCell = 0;
  float maxCell = 0;
  float avgCell = 0;
  float imbalanceMv = 0;

  uint8_t tempCount = 0;
  float temps[MAX_TEMPS] = {0};
  bool tempAvailable[MAX_TEMPS] = {false};

  float currentA = 0;
  float packVoltageV = 0;
  float remainingAh = 0;
  uint8_t customCount = 0;
  float fullCapacityAh = 0;
  uint16_t cycles = 0;
  float designCapacityAh = 0;
  uint8_t soc = 0;
  uint32_t cumulativeChargeAh = 0;
  uint32_t cumulativeDischargeAh = 0;
  uint8_t soh = 0;
  float independentVoltageV = 0;
  float independentCurrentA = 0;
};

BMSData bms;

uint16_t readU16(uint8_t *d, int p) {
  return ((uint16_t)d[p] << 8) | d[p + 1];
}

int16_t readS16(uint8_t *d, int p) {
  return (int16_t)readU16(d, p);
}

uint32_t readU32(uint8_t *d, int p) {
  return ((uint32_t)d[p] << 24) |
         ((uint32_t)d[p + 1] << 16) |
         ((uint32_t)d[p + 2] << 8) |
         ((uint32_t)d[p + 3]);
}

int hexValue(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  return -1;
}

bool readHexByte(const String &s, int p, uint8_t &value) {
  if (p + 1 >= (int)s.length()) return false;
  int h = hexValue(s[p]);
  int l = hexValue(s[p + 1]);
  if (h < 0 || l < 0) return false;
  value = (h << 4) | l;
  return true;
}

uint16_t calculateChecksum(const String &s, int endPos) {
  uint32_t sum = 0;
  for (int i = 1; i < endPos; i++) {
    sum += (uint8_t)s[i];
  }
  return (uint16_t)(-sum);
}

bool checkLengthChecksum(uint16_t lengthField) {
  uint16_t lenID = lengthField & 0x0FFF;
  uint8_t received = (lengthField >> 12) & 0x0F;
  uint8_t sum = ((lenID >> 8) & 0x0F) + ((lenID >> 4) & 0x0F) + (lenID & 0x0F);
  uint8_t calculated = (0x10 - (sum & 0x0F)) & 0x0F;
  return received == calculated;
}

String buildBMSJson() {
  String json = "{";
  json += "\"valid\":" + String(bms.valid ? "true" : "false") + ",";
  json += "\"status\":\"" + bms.lastError + "\",";
  json += "\"uptime_s\":" + String(millis() / 1000) + ",";
  json += "\"age_s\":" + String(bms.lastUpdateMs > 0 ? (millis() - bms.lastUpdateMs) / 1000 : -1) + ",";
  json += "\"pack\":{";
  json += "\"voltage_v\":" + String(bms.packVoltageV, 3) + ",";
  json += "\"current_a\":" + String(bms.currentA, 2) + ",";
  json += "\"soc_pct\":" + String(bms.soc) + ",";
  json += "\"soh_pct\":" + String(bms.soh) + ",";
  json += "\"remaining_ah\":" + String(bms.remainingAh, 2) + ",";
  json += "\"full_capacity_ah\":" + String(bms.fullCapacityAh, 2) + ",";
  json += "\"design_capacity_ah\":" + String(bms.designCapacityAh, 2) + ",";
  json += "\"cycles\":" + String(bms.cycles) + ",";
  json += "\"cumulative_charge_ah\":" + String(bms.cumulativeChargeAh) + ",";
  json += "\"cumulative_discharge_ah\":" + String(bms.cumulativeDischargeAh) + ",";
  json += "\"independent_voltage_v\":" + String(bms.independentVoltageV, 3) + ",";
  json += "\"independent_current_a\":" + String(bms.independentCurrentA, 2);
  json += "},";

  json += "\"cells\":{";
  json += "\"count\":" + String(bms.cellCount) + ",";
  json += "\"min_v\":" + String(bms.minCell, 3) + ",";
  json += "\"max_v\":" + String(bms.maxCell, 3) + ",";
  json += "\"avg_v\":" + String(bms.avgCell, 3) + ",";
  json += "\"imbalance_mv\":" + String(bms.imbalanceMv, 0) + ",";
  json += "\"voltages_v\":[";
  for (int i = 0; i < bms.cellCount; i++) {
    if (i > 0) json += ",";
    json += String(bms.cellVoltage[i], 3);
  }
  json += "]},";

  json += "\"temperatures_c\":[";
  for (int i = 0; i < bms.tempCount; i++) {
    if (i > 0) json += ",";
    json += bms.tempAvailable[i] ? String(bms.temps[i], 1) : "null";
  }
  json += "]";
  json += "}";
  return json;
}

void decodeBMS(String frame) {
  frame.trim();
  bms.rawFrame = frame;

  if (frame.length() < 17 || frame[0] != '~') {
    bms.valid = false;
    bms.lastError = "Trama no valida";
    Serial.println("ERROR: Trama no valida");
    return;
  }

  uint8_t version, address, cid1, rtn;
  if (!readHexByte(frame, 1, version) ||
      !readHexByte(frame, 3, address) ||
      !readHexByte(frame, 5, cid1) ||
      !readHexByte(frame, 7, rtn)) {
    bms.valid = false;
    bms.lastError = "Error leyendo cabecera";
    Serial.println("ERROR: Cabecera");
    return;
  }

  uint8_t lenBytes[2];
  if (!readHexByte(frame, 9, lenBytes[0]) ||
      !readHexByte(frame, 11, lenBytes[1])) {
    bms.valid = false;
    bms.lastError = "Error leyendo LENGTH";
    Serial.println("ERROR: LENGTH");
    return;
  }

  uint16_t lengthField = ((uint16_t)lenBytes[0] << 8) | lenBytes[1];
  uint16_t infoLength = lengthField & 0x0FFF;

  if (rtn != 0x00) {
    bms.valid = false;
    bms.lastError = "BMS informa RTN != 0x00";
    Serial.println("ERROR: BMS informa respuesta no correcta");
    return;
  }

  if (!checkLengthChecksum(lengthField)) {
    bms.valid = false;
    bms.lastError = "LCHKSUM incorrecto";
    Serial.println("ERROR: LCHKSUM incorrecto");
    return;
  }

  if ((infoLength % 2) != 0 || infoLength / 2 > sizeof(dataInfo)) {
    bms.valid = false;
    bms.lastError = "Longitud INFO incorrecta";
    Serial.println("ERROR: Longitud INFO incorrecta");
    return;
  }

  int checksumPos = 13 + infoLength;
  if ((int)frame.length() != checksumPos + 4) {
    bms.valid = false;
    bms.lastError = "Longitud de trama incorrecta";
    Serial.println("ERROR: Longitud de trama incorrecta");
    return;
  }

  int dataBytes = infoLength / 2;
  for (int i = 0; i < dataBytes; i++) {
    if (!readHexByte(frame, 13 + i * 2, dataInfo[i])) {
      bms.valid = false;
      bms.lastError = "INFO no hexadecimal";
      Serial.println("ERROR: INFO no hexadecimal");
      return;
    }
  }

  uint8_t cs1, cs2;
  if (!readHexByte(frame, checksumPos, cs1) ||
      !readHexByte(frame, checksumPos + 2, cs2)) {
    bms.valid = false;
    bms.lastError = "Error leyendo CHECKSUM";
    Serial.println("ERROR: CHECKSUM");
    return;
  }

  uint16_t receivedChecksum = ((uint16_t)cs1 << 8) | cs2;
  uint16_t calculatedChecksum = calculateChecksum(frame, checksumPos);
  if (receivedChecksum != calculatedChecksum) {
    bms.valid = false;
    bms.lastError = "CHECKSUM no coincide";
    Serial.println("ERROR: CHECKSUM NO COINCIDE");
    return;
  }

  int p = 0;
  uint8_t infoFlag = dataInfo[p++];
  (void)infoFlag;
  uint8_t packCount = dataInfo[p++];

  if (packCount != 1) {
    bms.valid = false;
    bms.lastError = "Este programa requiere exactamente 1 PACK";
    Serial.println("ERROR: Este ejemplo requiere un PACK");
    return;
  }

  uint8_t cellCount = dataInfo[p++];
  if (cellCount == 0 || cellCount > MAX_CELLS) {
    bms.valid = false;
    bms.lastError = "Numero de celdas invalido";
    Serial.println("ERROR: Numero de celdas");
    return;
  }

  float minC = 100.0f, maxC = 0.0f, sumC = 0.0f;
  for (int i = 0; i < cellCount; i++) {
    uint16_t raw = readU16(dataInfo, p);
    p += 2;
    float v = raw / 1000.0f;
    bms.cellVoltage[i] = v;
    if (v < minC) minC = v;
    if (v > maxC) maxC = v;
    sumC += v;
  }

  uint8_t tempCount = dataInfo[p++];
  if (tempCount > MAX_TEMPS) {
    bms.valid = false;
    bms.lastError = "Numero de temperaturas invalido";
    Serial.println("ERROR: Numero de temperaturas");
    return;
  }

  for (int i = 0; i < tempCount; i++) {
    uint16_t raw = readU16(dataInfo, p);
    p += 2;
    if (raw == 0x8000) {
      bms.tempAvailable[i] = false;
      bms.temps[i] = 0.0f;
    } else {
      bms.tempAvailable[i] = true;
      bms.temps[i] = (raw - 2731.0f) / 10.0f;
    }
  }

  int16_t rawCurrent = readS16(dataInfo, p); p += 2;
  uint16_t rawVoltage = readU16(dataInfo, p); p += 2;
  uint16_t rawRemaining = readU16(dataInfo, p); p += 2;
  uint8_t customCount = dataInfo[p++];
  uint16_t rawFullCapacity = readU16(dataInfo, p); p += 2;
  uint16_t cycles = readU16(dataInfo, p); p += 2;
  uint16_t rawDesign = readU16(dataInfo, p); p += 2;
  uint8_t soc = dataInfo[p++];
  uint32_t cumulativeCharge = readU32(dataInfo, p); p += 4;
  uint32_t cumulativeDischarge = readU32(dataInfo, p); p += 4;
  uint8_t soh = dataInfo[p++];
  uint16_t indepV = readU16(dataInfo, p); p += 2;
  int16_t indepI = readS16(dataInfo, p); p += 2;

  bms.version = version;
  bms.address = address;
  bms.cid1 = cid1;
  bms.rtn = rtn;
  bms.packCount = packCount;
  bms.cellCount = cellCount;
  bms.minCell = minC;
  bms.maxCell = maxC;
  bms.avgCell = sumC / cellCount;
  bms.imbalanceMv = (maxC - minC) * 1000.0f;
  bms.tempCount = tempCount;

  bms.currentA = rawCurrent / 100.0f;
  bms.packVoltageV = rawVoltage / 1000.0f;
  bms.remainingAh = rawRemaining / 100.0f;
  bms.customCount = customCount;
  bms.fullCapacityAh = rawFullCapacity / 100.0f;
  bms.cycles = cycles;
  bms.designCapacityAh = rawDesign / 100.0f;
  bms.soc = soc;
  bms.cumulativeChargeAh = cumulativeCharge;
  bms.cumulativeDischargeAh = cumulativeDischarge;
  bms.soh = soh;
  bms.independentVoltageV = indepV / 1000.0f;
  bms.independentCurrentA = indepI / 100.0f;

  bms.valid = true;
  bms.lastError = "OK";
  bms.lastUpdateMs = millis();

  Serial.printf("BMS OK | V=%.3f V | I=%.2f A | SOC=%u%% | SOH=%u%% | Deseq=%.0f mV\n",
                bms.packVoltageV, bms.currentA, bms.soc, bms.soh, bms.imbalanceMv);
}

void handleApiBms() {
  server.sendHeader("Access-Control-Allow-Origin", "*");
  server.send(200, "application/json", buildBMSJson());
}

const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="es">
<head>
  <meta charset="UTF-8">
  <meta name="viewport" content="width=device-width, initial-scale=1.0">
  <title>Monitor PACE BMS - ESP32</title>
  <style>
    body { font-family: system-ui, -apple-system, sans-serif; background:#0f172a; color:#e2e8f0; margin:0; padding:16px; }
    .wrap { max-width:960px; margin:0 auto; }
    h1 { font-size:1.4rem; margin:0 0 6px; }
    .status { font-size:0.9rem; color:#94a3b8; margin-bottom:16px; }
    .ok { color:#4ade80; font-weight:600; }
    .err { color:#f87171; font-weight:600; }
    .grid { display:grid; grid-template-columns:repeat(auto-fit, minmax(150px,1fr)); gap:12px; margin-bottom:16px; }
    .card { background:#1e293b; border-radius:10px; padding:12px; border:1px solid #334155; }
    .lbl { font-size:0.78rem; color:#94a3b8; }
    .val { font-size:1.35rem; font-weight:700; margin-top:4px; }
    h2 { font-size:1.05rem; margin:18px 0 8px; color:#cbd5e1; }
    .cells { display:grid; grid-template-columns:repeat(auto-fit, minmax(105px,1fr)); gap:8px; }
    .cell { background:#1e293b; border-radius:8px; padding:8px 10px; border:1px solid #334155; font-size:0.9rem; }
  </style>
</head>
<body>
  <div class="wrap">
    <h1>Monitor PACE BMS (ESP32)</h1>
    <div class="status" id="st">Cargando...</div>
    <!--WIFI_LINK-->
    <div class="grid" id="pack"></div>
    <h2>Celdas</h2>
    <div class="cells" id="cells"></div>
    <h2>Temperaturas</h2>
    <div class="cells" id="temps"></div>
  </div>
  <script>
    async function loadBMS() {
      try {
        const r = await fetch('/api/bms');
        const d = await r.json();
        const st = document.getElementById('st');
        st.innerHTML = d.valid
          ? `<span class="ok">En línea</span> · Última lectura hace ${d.age_s} s · <a href="/api/bms" style="color:#38bdf8">/api/bms</a>`
          : `<span class="err">${d.status}</span>`;

        if (!d.valid) return;
        const p = d.pack, c = d.cells;
        const items = [
          ['Tensión Pack', p.voltage_v.toFixed(3) + ' V'],
          ['Corriente', p.current_a.toFixed(2) + ' A'],
          ['SOC', p.soc_pct + ' %'],
          ['SOH', p.soh_pct + ' %'],
          ['Cap. Restante', p.remaining_ah.toFixed(2) + ' Ah'],
          ['Cap. Total / Diseño', p.full_capacity_ah.toFixed(2) + ' / ' + p.design_capacity_ah.toFixed(2) + ' Ah'],
          ['Ciclos', p.cycles],
          ['Desequilibrio', c.imbalance_mv + ' mV'],
          ['Min / Max Celda', c.min_v.toFixed(3) + ' / ' + c.max_v.toFixed(3) + ' V']
        ];
        document.getElementById('pack').innerHTML = items.map(
          ([k,v]) => `<div class="card"><div class="lbl">${k}</div><div class="val">${v}</div></div>`
        ).join('');

        document.getElementById('cells').innerHTML = c.voltages_v.map(
          (v,i) => `<div class="cell"><div class="lbl">Celda ${i+1}</div><b>${v.toFixed(3)} V</b></div>`
        ).join('');

        document.getElementById('temps').innerHTML = d.temperatures_c.map(
          (t,i) => `<div class="cell"><div class="lbl">Sensor ${i+1}</div><b>${t === null ? 'N/D' : t.toFixed(1) + ' °C'}</b></div>`
        ).join('');
      } catch (e) {
        document.getElementById('st').innerHTML = '<span class="err">Sin conexión con ESP32</span>';
      }
    }
    loadBMS();
    setInterval(loadBMS, 5000);
  </script>
</body>
</html>
)rawliteral";

const char WIFI_PAGE_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="es">
<head>
  <meta charset="UTF-8">
  <meta name="viewport" content="width=device-width, initial-scale=1.0">
  <title>Wi-Fi - Monitor PACE BMS</title>
  <style>
    body { font-family: system-ui, -apple-system, sans-serif; background:#0f172a; color:#e2e8f0; margin:0; padding:16px; }
    .wrap { max-width:420px; margin:40px auto; }
    h1 { font-size:1.3rem; margin:0 0 6px; }
    p { color:#94a3b8; font-size:0.9rem; line-height:1.45; }
    label { display:block; font-size:0.8rem; color:#94a3b8; margin:14px 0 6px; }
    input { width:100%; box-sizing:border-box; padding:10px 12px; border-radius:8px; border:1px solid #334155; background:#1e293b; color:#e2e8f0; font-size:1rem; }
    button { width:100%; margin-top:20px; padding:12px; border:0; border-radius:8px; background:#2563eb; color:#fff; font-size:1rem; font-weight:600; cursor:pointer; }
    .msg { background:#1e293b; border:1px solid #334155; border-radius:8px; padding:12px; font-size:0.9rem; margin:14px 0 0; }
    .ok { color:#4ade80; }
    .err { color:#f87171; }
  </style>
</head>
<body>
  <div class="wrap">{{BODY}}</div>
</body>
</html>
)rawliteral";

String htmlEscape(const String &in) {
  String out;
  out.reserve(in.length());
  for (size_t i = 0; i < in.length(); i++) {
    char c = in[i];
    switch (c) {
      case '&': out += "&amp;"; break;
      case '<': out += "&lt;"; break;
      case '>': out += "&gt;"; break;
      case '"': out += "&quot;"; break;
      default: out += c;
    }
  }
  return out;
}

String renderWifiPage(const String &body) {
  String html = FPSTR(WIFI_PAGE_HTML);
  html.replace("{{BODY}}", body);
  return html;
}

String wifiFormBody(const String &mensaje) {
  String b;
  b += "<h1>Configurar Wi-Fi</h1>";
  b += "<p>Introduce el nombre y la contraseña de tu red. El ESP32 se reiniciará y se conectará con estos datos.</p>";
  b += mensaje;
  b += "<form method=\"POST\" action=\"/save-wifi\">";
  b += "<label for=\"ssid\">SSID (nombre de la red)</label>";
  b += "<input id=\"ssid\" name=\"ssid\" maxlength=\"32\" required value=\"" + htmlEscape(wifiSsid) + "\" autocomplete=\"off\">";
  b += "<label for=\"pass\">Password</label>";
  b += "<input id=\"pass\" name=\"pass\" type=\"password\" maxlength=\"64\" autocomplete=\"off\">";
  b += "<button type=\"submit\">Guardar y reiniciar</button>";
  b += "</form>";
  return b;
}

void handleRoot() {
  if (apMode) {
    server.send(200, "text/html", renderWifiPage(wifiFormBody("")));
    return;
  }

  String html = FPSTR(INDEX_HTML);
  html.replace("<!--WIFI_LINK-->",
               "<div style=\"margin:-8px 0 16px\"><a href=\"/wifi\" "
               "style=\"color:#64748b;font-size:0.8rem;text-decoration:none\">Cambiar red Wi-Fi</a></div>");
  server.send(200, "text/html", html);
}

void handleWifiPage() {
  server.send(200, "text/html", renderWifiPage(wifiFormBody("")));
}

void handleSaveWifi() {
  String ssid = server.arg("ssid");
  String pass = server.arg("pass");
  ssid.trim();

  if (ssid.length() == 0) {
    String msg = "<div class=\"msg err\">El SSID no puede estar vacío.</div>";
    server.send(400, "text/html", renderWifiPage(wifiFormBody(msg)));
    return;
  }

  prefs.begin("wifi", false);
  prefs.putString("ssid", ssid);
  prefs.putString("pass", pass);
  prefs.end();

  Serial.print("Nuevas credenciales guardadas para: ");
  Serial.println(ssid);

  String body;
  body += "<h1 class=\"ok\">Wi-Fi guardado</h1>";
  body += "<p>El ESP32 se está reiniciando para conectarse a <b>" + htmlEscape(ssid) + "</b>.</p>";
  body += "<p>Si conecta, entra a <b>http://IP-DEL-ESP32/</b> desde la misma red.</p>";
  body += "<p>Si no conecta, volverá a aparecer el punto de acceso <b>PACE_BMS_AP</b>.</p>";
  server.send(200, "text/html", renderWifiPage(body));

  delay(1500);
  ESP.restart();
}

void loadWifiCredentials() {
  prefs.begin("wifi", true);
  wifiSsid = prefs.getString("ssid", WIFI_SSID_DEFAULT);
  wifiPass = prefs.getString("pass", WIFI_PASS_DEFAULT);
  prefs.end();

  Serial.print("Credenciales cargadas para la red: ");
  Serial.println(wifiSsid);
}

bool connectWiFi() {
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(wifiSsid.c_str(), wifiPass.c_str());

  Serial.print("Conectando a Wi-Fi ");
  Serial.print(wifiSsid);
  unsigned long start = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - start < 15000) {
    delay(500);
    Serial.print(".");
  }
  Serial.println();

  if (WiFi.status() == WL_CONNECTED) {
    Serial.print("Conectado. IP del ESP32: http://");
    Serial.println(WiFi.localIP());
    return true;
  }

  Serial.println("No se pudo conectar en 15 s.");
  return false;
}

void startAccessPoint() {
  WiFi.mode(WIFI_AP);
  WiFi.softAPConfig(IPAddress(192, 168, 4, 1), IPAddress(192, 168, 4, 1), IPAddress(255, 255, 255, 0));
  WiFi.softAP(WIFI_AP_SSID, WIFI_AP_PASS);
  apMode = true;

  Serial.print("Modo AP activo. Red: ");
  Serial.print(WIFI_AP_SSID);
  Serial.print(" | Abre http://");
  Serial.println(WiFi.softAPIP());
}

unsigned long tiempoAnterior = 0;
bool primeraSolicitud = true;

void setup() {
  Serial.begin(115200);
  Serial2.begin(9600, SERIAL_8N1, RXD2, TXD2);
  delay(500);

  Serial.println("\nDECODIFICADOR PACE BMS - ESP32 WEB");

  loadWifiCredentials();
  if (!connectWiFi()) {
    startAccessPoint();
  }

  server.on("/", HTTP_GET, handleRoot);
  server.on("/api/bms", HTTP_GET, handleApiBms);
  server.on("/wifi", HTTP_GET, handleWifiPage);
  server.on("/save-wifi", HTTP_POST, handleSaveWifi);
  server.begin();
  Serial.println("Servidor HTTP iniciado en puerto 80.");
}

void loop() {
  server.handleClient();

  if (primeraSolicitud || (millis() - tiempoAnterior >= intervaloSolicitud)) {
    tiempoAnterior = millis();
    primeraSolicitud = false;

    if (USE_TEST_FRAME) {
      Serial.println("Modo prueba: decodificando testFrame...");
      decodeBMS(String(testFrame));
    } else {
      Serial2.print(solicitudBMS);
      Serial2.write(0x0D);
      Serial.print("Solicitud enviada al BMS: ");
      Serial.println(solicitudBMS);
    }
  }

  static String rxFrame = "";
  static bool receiving = false;

  while (Serial2.available() > 0) {
    char c = (char)Serial2.read();
    if (c == '~') {
      rxFrame = "~";
      receiving = true;
    } else if (receiving) {
      if (c == '\r') {
        decodeBMS(rxFrame);
        rxFrame = "";
        receiving = false;
      } else if (c != '\n') {
        if ((int)rxFrame.length() < MAX_FRAME) {
          rxFrame += c;
        } else {
          bms.valid = false;
          bms.lastError = "Trama supera MAX_FRAME";
          rxFrame = "";
          receiving = false;
        }
      }
    }
  }
}
