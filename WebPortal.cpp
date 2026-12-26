#include "WebPortal.h"

#include <WiFi.h>

#include "InverterJson.h"

namespace {

// Wraps every /inverter/q... query the same way: {"ok":true,"data":{...}}
// on success, {"ok":false,"error":"..."} (HTTP 500) on failure.
template <typename ResponseT>
void sendInverterQuery(WebServer& server, bool ok, const ResponseT& value) {
    if (!ok) {
        server.send(500, "application/json", "{\"ok\":false,\"error\":\"Query failed (timeout/CRC)\"}");
        return;
    }
    server.send(200, "application/json", "{\"ok\":true,\"data\":" + InverterJson::toJson(value) + "}");
}

// Wraps every /inverter/p... setting the same way: {"ok":true} on success,
// {"ok":false,"error":"..."} (HTTP 500) on failure/NAK.
void sendInverterSetResult(WebServer& server, bool ok) {
    if (ok) {
        server.send(200, "application/json", "{\"ok\":true}");
    } else {
        server.send(500, "application/json", "{\"ok\":false,\"error\":\"Command failed (timeout/CRC/NAK)\"}");
    }
}

} // namespace

WebPortal::WebPortal(TrackerConfig& config, InverterLink& inverter, EnergyLog& energyLog, InverterRelay& relay,
                      BuzzerIgnoreControl& buzzerIgnore, SelfMonitor& selfMonitor)
    : _config(config), _inverter(inverter), _energyLog(energyLog), _relay(relay), _buzzerIgnore(buzzerIgnore),
      _selfMonitor(selfMonitor), _server(80) {}

void WebPortal::begin() {
    WiFi.setTxPower(WIFI_POWER_19_5dBm);
    WiFi.setSleep(false);
    WiFi.mode(WIFI_AP);
    WiFi.softAP("Solar Tracker");
    IPAddress apIP = WiFi.softAPIP();
    // "*" (not a specific hostname) makes DNSServer answer every query with
    // our own IP, including a phone's connectivity-check domains
    // (connectivitycheck.gstatic.com, captive.apple.com, ...). Together with
    // the redirect in handleNotFound() that makes the OS treat this WiFi as a
    // captive portal and offer its "sign in" window.
    _dnsServer.start(53, "*", apIP);

    setupRoutes();
    _server.serveStatic("/", LittleFS, "/");
    _server.begin();
}

void WebPortal::update() {
    _dnsServer.processNextRequest();
    _server.handleClient();
}

void WebPortal::setupRoutes() {
    _server.on("/update", HTTP_GET, [this]() { handleUpdatePageGet(); });
    _server.on("/update", HTTP_POST, [this]() { handleUpdatePost(); }, [this]() { handleUpdateUpload(); });
    _server.on("/files", HTTP_GET, [this]() { handleFilesListGet(); });
    _server.on("/delete", HTTP_GET, [this]() { handleDeleteFileGet(); });

    _server.on("/", HTTP_GET, [this]() { handleRoot(); });
    _server.on("/portal", HTTP_GET, [this]() { handlePortalGet(); });
    _server.onNotFound([this]() { handleNotFound(); });
    _server.on("/log.bin", HTTP_GET, [this]() { streamStoredFile(EnergyLog::kLogPath, "application/octet-stream"); });
    _server.on("/ring.bin", HTTP_GET, [this]() { streamStoredFile(EnergyLog::kRingPath, "application/octet-stream"); });
    _server.on("/totals.bin", HTTP_GET, [this]() { streamStoredFile(EnergyLog::kTotalsPath, "application/octet-stream"); });
    _server.on("/timestamps.bin", HTTP_GET, [this]() { streamStoredFile(EnergyLog::kTimestampsPath, "application/octet-stream"); });

    _server.on("/live", HTTP_GET, [this]() { handleLive(); });
    _server.on("/toggle", HTTP_GET, [this]() { handleToggle(); });
    _server.on("/relay_lock", HTTP_GET, [this]() { handleRelayLockGet(); });
    _server.on("/time", HTTP_GET, [this]() { handleTimeSyncGet(); });
    _server.on("/maintenance/start", HTTP_GET, [this]() { handleMaintenanceStartGet(); });
    _server.on("/maintenance/end", HTTP_GET, [this]() { handleMaintenanceEndGet(); });
    _server.on("/fs_info", HTTP_GET, [this]() { handleFsInfoGet(); });
    _server.on("/system_info", HTTP_GET, [this]() { handleSystemInfoGet(); });
    _server.on("/selftest", HTTP_GET, [this]() { handleSelfTestGet(); });
    _server.on("/health", HTTP_GET, [this]() { _server.send(200, "text/plain", "ok"); }); // see SelfMonitor

    _server.on("/config.bin", HTTP_GET, [this]() { handleConfigGet(); });
    _server.on("/upload_config", HTTP_POST, [this]() { handleConfigUploadPost(); }, [this]() { handleConfigUploadFile(); });

    _server.on("/reset_logs", HTTP_GET, [this]() { handleResetLogsGet(); });
    _server.on("/reboot", HTTP_GET, [this]() { handleRebootGet(); });
    _server.on("/api/command", HTTP_POST, [this]() { handleApiCommandPost(); });

    // Served pre-gzipped (see WebServer::_streamFileCore()): opening a
    // ".gz"-suffixed file and passing the *uncompressed* content type here
    // makes streamFile() add the Content-Encoding: gzip header on its own,
    // so the URL/content-type the browser sees is unchanged - only the
    // bytes on LittleFS and on the wire are smaller.
    _server.on("/tailwind.js", HTTP_GET, [this]() { serveStaticAsset("/tailwind.js.gz", "application/javascript"); });
    _server.on("/lucide.js", HTTP_GET, [this]() { serveStaticAsset("/lucide.js.gz", "application/javascript"); });
    _server.on("/chart.js", HTTP_GET, [this]() { serveStaticAsset("/chart.js.gz", "application/javascript"); });

    _server.on("/inverter/qpi", HTTP_GET, [this]() { handleInvQpiGet(); });
    _server.on("/inverter/qid", HTTP_GET, [this]() { handleInvQidGet(); });
    _server.on("/inverter/qsid", HTTP_GET, [this]() { handleInvQsidGet(); });
    _server.on("/inverter/qvfw", HTTP_GET, [this]() { handleInvQvfwGet(); });
    _server.on("/inverter/qvfw2", HTTP_GET, [this]() { handleInvQvfw2Get(); });
    _server.on("/inverter/qpiri", HTTP_GET, [this]() { handleInvQpiriGet(); });
    _server.on("/inverter/qflag", HTTP_GET, [this]() { handleInvQflagGet(); });
    _server.on("/inverter/qmod", HTTP_GET, [this]() { handleInvQmodGet(); });
    _server.on("/inverter/qpiws", HTTP_GET, [this]() { handleInvQpiwsGet(); });
    _server.on("/inverter/qdi", HTTP_GET, [this]() { handleInvQdiGet(); });
    _server.on("/inverter/qmchgcr", HTTP_GET, [this]() { handleInvQmchgcrGet(); });
    _server.on("/inverter/qmuchgcr", HTTP_GET, [this]() { handleInvQmuchgcrGet(); });
    _server.on("/inverter/qmn", HTTP_GET, [this]() { handleInvQmnGet(); });
    _server.on("/inverter/qgmn", HTTP_GET, [this]() { handleInvQgmnGet(); });
    _server.on("/inverter/qbeqi", HTTP_GET, [this]() { handleInvQbeqiGet(); });
    _server.on("/inverter/qpgsn", HTTP_GET, [this]() { handleInvQpgsnGet(); });

    _server.on("/inverter/pe_pd", HTTP_GET, [this]() { handleInvSetFlagsGet(); });
    _server.on("/inverter/pf", HTTP_GET, [this]() { handleInvResetDefaultsGet(); });
    _server.on("/inverter/mnchgc", HTTP_GET, [this]() { handleInvSetMaxChargingCurrentGet(); });
    _server.on("/inverter/muchgc", HTTP_GET, [this]() { handleInvSetMaxUtilityChargingCurrentGet(); });
    _server.on("/inverter/pop", HTTP_GET, [this]() { handleInvSetOutputSourcePriorityGet(); });
    _server.on("/inverter/pbcv", HTTP_GET, [this]() { handleInvSetBatteryVoltageBackToUtilityGet(); });
    _server.on("/inverter/pcp", HTTP_GET, [this]() { handleInvSetChargerSourcePriorityGet(); });
    _server.on("/inverter/pgr", HTTP_GET, [this]() { handleInvSetGridWorkingRangeGet(); });
    _server.on("/inverter/pbt", HTTP_GET, [this]() { handleInvSetBatteryTypeGet(); });
    _server.on("/inverter/psdv", HTTP_GET, [this]() { handleInvSetBatteryCutOffVoltageGet(); });
    _server.on("/inverter/pcvv", HTTP_GET, [this]() { handleInvSetBatteryCvChargingVoltageGet(); });
    _server.on("/inverter/pbft", HTTP_GET, [this]() { handleInvSetBatteryFloatChargingVoltageGet(); });
    _server.on("/inverter/pbeqe", HTTP_GET, [this]() { handleInvSetBatteryEqualizationEnabledGet(); });
    _server.on("/inverter/pbeqt", HTTP_GET, [this]() { handleInvSetBatteryEqualizationTimeGet(); });
    _server.on("/inverter/pbeqp", HTTP_GET, [this]() { handleInvSetBatteryEqualizationPeriodGet(); });
    _server.on("/inverter/pbeqv", HTTP_GET, [this]() { handleInvSetBatteryEqualizationVoltageGet(); });
    _server.on("/inverter/pbeqot", HTTP_GET, [this]() { handleInvSetBatteryEqualizationOverTimeGet(); });
    _server.on("/inverter/pcvt", HTTP_GET, [this]() { handleInvSetMaxChargingTimeAtCvGet(); });

    _server.on("/inverter/ignore_buzzer", HTTP_GET, [this]() { handleInvIgnoreBuzzerGet(); });
}

// ----- Generic LittleFS file upload (unrelated to config) -----

void WebPortal::handleUpdatePageGet() {
    // Two upload paths to the same /update endpoint (handleUpdateUpload()
    // doesn't care how the bytes were produced, so no backend change was
    // needed here): the "compressed" one gzips the file client-side via the
    // browser's own CompressionStream API and appends ".gz" to the name
    // before uploading; the plain one uploads whatever was selected
    // unmodified - for files you already compressed yourself, or that
    // shouldn't be compressed at all, or if the browser doesn't support
    // CompressionStream (Safari <16.4, older browsers). Uploading a name
    // that already exists on LittleFS just replaces it (handleUpdateUpload()
    // opens the file with "w", which truncates). Both uploads go through
    // fetch() rather than a real form submit so the page (and its file list
    // below) stays put instead of navigating to the plain-text response.
    _server.send(200, "text/html", R"HTML(<!DOCTYPE html>
<html>
<head>
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>LittleFS Upload</title>
<style>
body{font-family:sans-serif;padding:20px;max-width:480px;margin:0 auto;}
.box{border:1px solid #ccc;border-radius:8px;padding:16px;margin-bottom:20px;}
button,input[type=submit]{padding:8px 16px;margin-top:8px;}
#gzip-status,#plain-status{margin-top:10px;font-size:14px;}
#gzip-unsupported{color:#b00;display:none;}
#file-list{list-style:none;padding:0;margin:0;}
#file-list li{display:flex;justify-content:space-between;align-items:center;gap:8px;padding:6px 0;border-bottom:1px solid #eee;}
#file-list li:last-child{border-bottom:none;}
#file-list .fname{word-break:break-all;}
#file-list .fsize{color:#666;font-size:12px;white-space:nowrap;}
#file-list button.del{background:#c00;color:#fff;border:none;border-radius:4px;padding:4px 10px;cursor:pointer;flex-shrink:0;}
#file-list-status{font-size:14px;color:#666;}
</style>
</head>
<body>
<h2>LittleFS Datei Upload</h2>

<p id="portal-hint" style="display:none;color:#b00;">Im Anmeldefenster des Handys l&auml;sst sich keine Datei ausw&auml;hlen. Bitte 192.168.4.1/update in Chrome oder Safari &ouml;ffnen.</p>

<div class="box">
<h3>Komprimiert hochladen (.gz)</h3>
<p>Komprimiert die Datei im Browser (gzip) und h&auml;ngt .gz an den Dateinamen an, bevor sie hochgeladen wird.</p>
<input type="file" id="gzip-file">
<br><br>
<button id="gzip-btn" onclick="uploadCompressed()">Komprimiert hochladen</button>
<p id="gzip-unsupported">Dieser Browser unterst&uuml;tzt keine Client-Kompression. Bitte die Datei manuell komprimieren (z.B. mit gzip) und &uuml;ber "Unkomprimiert hochladen" mit .gz-Endung hochladen.</p>
<p id="gzip-status"></p>
</div>

<div class="box">
<h3>Unkomprimiert hochladen</h3>
<p>L&auml;dt die Datei 1:1 hoch, ohne &Auml;nderung - f&uuml;r bereits komprimierte Dateien oder Dateien, die nicht komprimiert werden sollen.</p>
<input type="file" id="plain-file">
<br><br>
<button onclick="uploadPlain()">Hochladen</button>
<p id="plain-status"></p>
</div>

<div class="box">
<h3>Dateien auf dem ESP</h3>
<p id="file-list-status">Lade...</p>
<ul id="file-list"></ul>
</div>

<script>
if (/; wv\)/.test(navigator.userAgent) ||
            (/iPhone|iPad|iPod/.test(navigator.userAgent) && !/Safari\//.test(navigator.userAgent))) {
    document.getElementById("portal-hint").style.display = "block";
}

if (typeof CompressionStream === "undefined") {
    document.getElementById("gzip-unsupported").style.display = "block";
    document.getElementById("gzip-btn").disabled = true;
}

async function uploadCompressed() {
    const input = document.getElementById("gzip-file");
    const status = document.getElementById("gzip-status");
    if (!input.files.length) { status.textContent = "Bitte zuerst eine Datei auswaehlen."; return; }

    const file = input.files[0];
    status.textContent = "Komprimiere...";
    try {
        const compressedStream = file.stream().pipeThrough(new CompressionStream("gzip"));
        const compressedBlob = await new Response(compressedStream).blob();

        const formData = new FormData();
        formData.append("update", compressedBlob, file.name + ".gz");

        status.textContent = "Lade hoch...";
        const res = await fetch("/update", { method: "POST", body: formData });
        const text = await res.text();
        status.textContent = res.ok
            ? ("Erfolg: " + file.name + ".gz (" + compressedBlob.size + " von " + file.size + " Bytes)")
            : ("Fehler: " + text);
    } catch (err) {
        // Die Verbindung kann abreissen, obwohl der Upload auf dem ESP schon
        // durchgelaufen ist (z.B. wenn das Handy/der Tab waehrend des
        // Uploads in den Hintergrund/Sperrbildschirm geht) - die Dateiliste
        // unten zeigt den tatsaechlichen Stand, unabhaengig von dieser
        // Statusmeldung.
        status.textContent = "Verbindung unterbrochen (" + err + "). Bitte in der Liste unten pruefen, ob die Datei trotzdem angekommen ist.";
    } finally {
        loadFileList();
    }
}

async function uploadPlain() {
    const input = document.getElementById("plain-file");
    const status = document.getElementById("plain-status");
    if (!input.files.length) { status.textContent = "Bitte zuerst eine Datei auswaehlen."; return; }

    const file = input.files[0];
    const formData = new FormData();
    formData.append("update", file, file.name);

    status.textContent = "Lade hoch...";
    try {
        const res = await fetch("/update", { method: "POST", body: formData });
        const text = await res.text();
        status.textContent = res.ok ? ("Erfolg: " + file.name) : ("Fehler: " + text);
    } catch (err) {
        status.textContent = "Verbindung unterbrochen (" + err + "). Bitte in der Liste unten pruefen, ob die Datei trotzdem angekommen ist.";
    } finally {
        loadFileList();
    }
}

async function loadFileList() {
    const status = document.getElementById("file-list-status");
    const list = document.getElementById("file-list");
    status.textContent = "Lade...";
    list.innerHTML = "";
    try {
        const res = await fetch("/files");
        if (!res.ok) throw new Error("HTTP " + res.status);
        const files = await res.json();
        if (!files.length) {
            status.textContent = "Keine Dateien vorhanden.";
            return;
        }
        status.textContent = "";
        files.sort((a, b) => a.name.localeCompare(b.name));
        for (const f of files) {
            const li = document.createElement("li");

            const nameSpan = document.createElement("span");
            nameSpan.className = "fname";
            nameSpan.textContent = f.name;

            const sizeSpan = document.createElement("span");
            sizeSpan.className = "fsize";
            sizeSpan.textContent = (f.size / 1024).toFixed(1) + " KB";

            const delBtn = document.createElement("button");
            delBtn.className = "del";
            delBtn.textContent = "Loeschen";
            delBtn.onclick = () => deleteFile(delBtn, f.name);

            li.appendChild(nameSpan);
            li.appendChild(sizeSpan);
            li.appendChild(delBtn);
            list.appendChild(li);
        }
    } catch (err) {
        status.textContent = "Fehler: " + err;
    }
}

// Zweimal tippen statt confirm()/alert(): solche Dialoge zeigt nicht jeder
// Browser an, und dann wuerde der Knopf scheinbar nichts tun.
async function deleteFile(button, name) {
    if (!button.dataset.armed) {
        button.dataset.armed = "1";
        button.textContent = "Wirklich?";
        setTimeout(() => { delete button.dataset.armed; button.textContent = "Loeschen"; }, 4000);
        return;
    }
    const status = document.getElementById("file-list-status");
    try {
        const res = await fetch("/delete?path=" + encodeURIComponent(name));
        const text = await res.text();
        if (!res.ok) { status.textContent = "Fehler: " + text; return; }
        loadFileList();
    } catch (err) {
        status.textContent = "Fehler: " + err;
    }
}

loadFileList();
</script>
</body>
</html>
)HTML");
}

void WebPortal::handleUpdatePost() {
    _server.send(200, "text/plain", "Upload erfolgreich!");
}

void WebPortal::handleFilesListGet() {
    String json = "[";
    File root = LittleFS.open("/");
    bool first = true;
    for (File entry = root.openNextFile(); entry; entry = root.openNextFile()) {
        if (entry.isDirectory()) continue;

        String name = entry.name();
        if (!name.startsWith("/")) name = "/" + name;
        name.replace("\\", "\\\\");
        name.replace("\"", "\\\"");

        if (!first) json += ",";
        first = false;
        json += "{\"name\":\"" + name + "\",\"size\":" + String((unsigned long)entry.size()) + "}";
    }
    json += "]";
    _server.send(200, "application/json", json);
}

void WebPortal::handleDeleteFileGet() {
    if (!_server.hasArg("path")) {
        _server.send(400, "text/plain", "path fehlt");
        return;
    }
    String path = _server.arg("path");
    if (!path.startsWith("/")) path = "/" + path;

    if (!LittleFS.exists(path)) {
        _server.send(404, "text/plain", path + " existiert nicht.");
        return;
    }
    if (LittleFS.remove(path)) {
        _server.send(200, "text/plain", path + " geloescht.");
    } else {
        _server.send(500, "text/plain", "Loeschen von " + path + " fehlgeschlagen.");
    }
}

void WebPortal::handleUpdateUpload() {
    HTTPUpload& upload = _server.upload();

    if (upload.status == UPLOAD_FILE_START) {
        String filename = upload.filename;
        if (!filename.startsWith("/")) filename = "/" + filename;

        Serial.printf("Upload startet: %s\n", filename.c_str());
        _uploadFile = LittleFS.open(filename, "w");
    } else if (upload.status == UPLOAD_FILE_WRITE) {
        if (_uploadFile) _uploadFile.write(upload.buf, upload.currentSize);
    } else if (upload.status == UPLOAD_FILE_END) {
        if (_uploadFile) {
            _uploadFile.close();
            Serial.printf("Upload beendet! Groesse: %u Bytes\n", upload.totalSize);
        }
    }
}

// ----- Dashboard / data endpoints -----

void WebPortal::handleRoot() {
    // Served pre-gzipped - see the /tailwind.js etc. routes below for why
    // this doesn't need its own Content-Encoding handling.
    File file = LittleFS.open("/index.html.gz", "r");
    if (!file) {
        _server.send(404, "text/plain", "index.html.gz nicht gefunden!");
        return;
    }
    _server.streamFile(file, "text/html");
    file.close();
}

void WebPortal::handleNotFound() {
    // Addressed to us, so really a missing file. Anything else is a phone
    // checking for internet (or someone typing some other address) and gets
    // sent to the start page of the captive portal.
    const String ip = WiFi.softAPIP().toString();
    const String host = _server.hostHeader();
    if (host.startsWith(ip) || host.startsWith("solar.tracker")) {
        _server.send(404, "text/plain", "Nicht gefunden");
        return;
    }
    _server.sendHeader("Location", "http://" + ip + "/portal");
    _server.sendHeader("Cache-Control", "no-store");
    _server.send(302, "text/plain", "");
}

void WebPortal::handlePortalGet() {
    // Shown in the phone's sign-in window. That is a stripped-down browser
    // which keeps every link to itself - it can't hand the address over to
    // Chrome or Safari, hence the address to type in. No external assets, so
    // it appears at once.
    _server.send(200, "text/html; charset=utf-8", R"HTML(<!DOCTYPE html>
<html lang="de">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Solar Tracker</title>
<style>
body{font-family:sans-serif;background:#0f172a;color:#e2e8f0;margin:0;padding:24px;text-align:center;}
.wrap{max-width:360px;margin:0 auto;}
a.btn{display:block;background:#3b82f6;color:#fff;text-decoration:none;font-size:20px;font-weight:bold;padding:18px;border-radius:12px;margin:24px 0 32px;}
p{color:#94a3b8;line-height:1.5;text-align:left;}
.addr{display:block;font-family:monospace;font-size:26px;color:#fff;user-select:all;-webkit-user-select:all;}
</style>
</head>
<body>
<div class="wrap">
<h1>Solar Tracker</h1>
<a class="btn" href="/?portal=1">Website &ouml;ffnen</a>
<p>Lieber in Chrome oder Safari? Dort diese Adresse eingeben:</p>
<span class="addr">192.168.4.1</span>
<p>L&auml;dt die Seite dort nicht, die mobilen Daten ausschalten.</p>
</div>
</body>
</html>
)HTML");
}

void WebPortal::streamStoredFile(const char* path, const char* contentType) {
    if (!LittleFS.exists(path)) {
        Serial.printf("%s gibs nicht\n", path);
        _server.send(404, "text/plain", String(path) + " existiert noch nicht.");
        return;
    }
    File file = LittleFS.open(path, "r");
    _server.streamFile(file, contentType);
    file.close();
}

void WebPortal::handleLive() {
    const InverterReading& reading = _inverter.lastReading();
    char buf[200];
    snprintf(buf, sizeof(buf),
             "{\"sol_v\":%.2f,\"sol_a\":%.2f,\"bat_v\":%.2f,\"bat_a\":%.2f,\"out_pow\":%d,\"bat_per\":%d",
             reading.solarVoltage, reading.solarCurrent, reading.batteryVoltage, reading.batteryCurrent,
             reading.outputPowerW, reading.batteryPercent);

    // The full QPIGS reply behind the trimmed fields above - the Inverter
    // tab's live feed reads "full" instead of triggering its own QPIGS
    // query, reusing this same 2s poll() cycle.
    String out = buf;
    out += ",\"full\":" + InverterJson::toJson(_inverter.lastStatus());

    // Battery-low buzzer state (see BuzzerIgnoreControl) - also just reused
    // from its own background poll, no extra query triggered from here.
    out += ",\"buzz\":{\"lowAlarm\":" + String(_buzzerIgnore.batteryLowAlarmActive() ? "true" : "false") +
           ",\"ignoreActive\":" + String(_buzzerIgnore.ignoreActive() ? "true" : "false") + "}";

    out += ",\"relay\":{\"webLock\":" + String(_relay.webLocked() ? "true" : "false") +
           ",\"switchLock\":" + String(_relay.switchLocked() ? "true" : "false") + "}}";

    _server.send(200, "application/json", out);
}

void WebPortal::handleToggle() {
    if (!_relay.toggle(_server.arg("force") == "1")) {
        _server.send(409, "text/plain",
                     _relay.switchLocked() ? "Die Ger\u00e4testeuerung ist per Hardware-Schalter deaktiviert."
                                           : "Die Ger\u00e4testeuerung ist auf der Website deaktiviert.");
        return;
    }
    _server.send(200, "text/plain", "Inverter Toggle aktiviert!");
}

void WebPortal::handleRelayLockGet() {
    if (!_server.hasArg("locked")) {
        _server.send(400, "text/plain", "locked fehlt");
        return;
    }
    bool locked = _server.arg("locked") != "0";
    if (!_relay.setWebLock(locked)) {
        _server.send(500, "text/plain", "Aktiv, aber Speichern fehlgeschlagen - gilt nur bis zum Neustart.");
        return;
    }
    _server.send(200, "text/plain",
                 locked ? "Steuerung gesperrt - Inverter bleibt an." : "Steuerung durch den ESP wieder erlaubt.");
}

bool WebPortal::readClientEpoch(uint32_t& outEpoch) {
    // The device has neither an RTC nor internet access - a connecting
    // browser's local clock (which needs no internet either, it's just the
    // OS's own clock) is the only source of real time it ever gets.
    if (!_server.hasArg("epoch")) {
        _server.send(400, "text/plain", "epoch fehlt");
        return false;
    }

    long epoch = _server.arg("epoch").toInt();
    constexpr long kMinPlausibleEpoch = 1735689600L; // 2025-01-01, guards against an unset/wrong client clock
    if (epoch < kMinPlausibleEpoch) {
        _server.send(400, "text/plain", "Uhrzeit unplausibel");
        return false;
    }

    outEpoch = (uint32_t)epoch;
    return true;
}

void WebPortal::handleTimeSyncGet() {
    // See EnergyLog::noteClientTime() for the once-per-24h checkpoint logic.
    uint32_t epoch;
    if (!readClientEpoch(epoch)) return;

    _energyLog.noteClientTime(epoch, _config.loggingEnabled);
    _server.send(200, "text/plain", "OK");
}

void WebPortal::handleMaintenanceStartGet() {
    // Pauses log.bin persistence for a planned interruption (reflash,
    // power-off, ...): backdates a timestamp to the last sample already
    // written (see EnergyLog::startMaintenance()), then disables logging.
    // Pairs with /maintenance/end once the device is back.
    uint32_t epoch;
    if (!readClientEpoch(epoch)) return;

    _energyLog.startMaintenance(epoch);
    _config.loggingEnabled = false;
    _config.save();
    _server.send(200, "text/plain", "Wartungsmodus aktiv - Speichern pausiert.");
}

void WebPortal::handleMaintenanceEndGet() {
    // Re-enables logging and anchors the next sample to now (see
    // EnergyLog::endMaintenance()), so the gap since /maintenance/start is
    // bracketed by two back-to-back timestamps.bin entries instead of being
    // silently spread across it by the usual fixed-interval assumption.
    uint32_t epoch;
    if (!readClientEpoch(epoch)) return;

    _config.loggingEnabled = true;
    _config.save();
    _energyLog.endMaintenance(epoch);
    _server.send(200, "text/plain", "Wartungsmodus beendet - Speichern aktiv.");
}

void WebPortal::handleFsInfoGet() {
    char buf[64];
    snprintf(buf, sizeof(buf), "{\"total\":%lu,\"used\":%lu}",
             (unsigned long)LittleFS.totalBytes(), (unsigned long)LittleFS.usedBytes());
    _server.send(200, "application/json", buf);
}

void WebPortal::handleSystemInfoGet() {
    String json = "{\"boot\":\"" + String(SelfMonitor::describe(_selfMonitor.bootReason())) + "\",\"selftest\":\"" +
                  _selfMonitor.selfTestStatus() + "\",\"selftestEnabled\":" +
                  (_selfMonitor.selfTestEnabled() ? "true" : "false");
    if (_selfMonitor.hasFault()) {
        json += ",\"fault\":\"" + String(SelfMonitor::describe(_selfMonitor.lastFault())) +
                "\",\"bootsSinceFault\":" + String((unsigned long)_selfMonitor.bootsSinceFault());
    }
    json += "}";
    _server.send(200, "application/json", json);
}

void WebPortal::handleSelfTestGet() {
    if (!_server.hasArg("enabled")) {
        _server.send(400, "text/plain", "enabled fehlt");
        return;
    }
    bool enabled = _server.arg("enabled") != "0";
    if (!_selfMonitor.setSelfTestEnabled(enabled)) {
        _server.send(500, "text/plain", "Aktiv, aber Speichern fehlgeschlagen - gilt nur bis zum Neustart.");
        return;
    }
    _server.send(200, "text/plain", enabled ? "Selbsttest aktiviert." : "Selbsttest deaktiviert.");
}

void WebPortal::handleRebootGet() {
    _server.send(200, "text/plain", "ESP32 startet neu");
    delay(1000);
    ESP.restart();
}

void WebPortal::handleResetLogsGet() {
    _energyLog.resetAll();
    _server.send(200, "text/plain", "Alle Logs und Statistiken wurden erfolgreich gelöscht!");
}

void WebPortal::handleApiCommandPost() {
    if (!_server.hasArg("cmd")) {
        _server.send(400, "text/plain", "Kein Befehl angegeben!");
        return;
    }

    String cmd = _server.arg("cmd");
    unsigned long timeoutMs = 3000;
    if (_server.hasArg("timeout")) timeoutMs = _server.arg("timeout").toInt();

    char outBuffer[256];
    outBuffer[0] = '\0';
    bool success = _inverter.sendRawCommand(cmd.c_str(), outBuffer, sizeof(outBuffer), timeoutMs);

    if (success) {
        _server.send(200, "text/plain", String(outBuffer));
    } else {
        _server.send(500, "text/plain", "Fehler: Timeout, CRC-Fehler oder fehlerhafte Antwort!");
    }
}

// ----- Config download/upload -----

void WebPortal::handleConfigGet() {
    _config.save();
    if (!LittleFS.exists(TrackerConfig::kPath)) {
        _server.send(404, "text/plain", "config.bin existiert nicht.");
        return;
    }
    File file = LittleFS.open(TrackerConfig::kPath, "r");
    _server.streamFile(file, "application/octet-stream");
    file.close();
}

void WebPortal::handleConfigUploadPost() {
    if (!_config.load()) {
        _server.send(500, "text/plain", "Fehler beim Anwenden der Config!");
    } else {
        _server.send(200, "text/plain", "Config hochgeladen und angewendet!");
    }
}

void WebPortal::handleConfigUploadFile() {
    HTTPUpload& upload = _server.upload();

    if (upload.status == UPLOAD_FILE_START) {
        _uploadFile = LittleFS.open(TrackerConfig::kPath, "w");
    } else if (upload.status == UPLOAD_FILE_WRITE) {
        if (_uploadFile) _uploadFile.write(upload.buf, upload.currentSize);
    } else if (upload.status == UPLOAD_FILE_END) {
        if (_uploadFile) _uploadFile.close();
    }
}

// ----- Static JS assets bundled on LittleFS -----

void WebPortal::serveStaticAsset(const String& path, const char* contentType) {
    Serial.printf("\n[WEB] >>> Anfrage empfangen fuer: %s\n", path.c_str());

    if (!LittleFS.exists(path)) {
        Serial.printf("[WEB] !!! FEHLER: %s existiert nicht auf dem LittleFS!\n", path.c_str());
        _server.send(404, "text/plain", "File Not Found");
        return;
    }

    File file = LittleFS.open(path, "r");
    if (!file) {
        Serial.printf("[WEB] !!! FEHLER: Konnte %s nicht oeffnen (Speicherfehler?)\n", path.c_str());
        _server.send(500, "text/plain", "Internal Server Error");
        return;
    }

    size_t fileSize = file.size();
    Serial.printf("[WEB] --- Datei gefunden. Groesse: %u Bytes. Starte Transfer...\n", fileSize);

    _server.sendHeader("Cache-Control", "max-age=2592000, public");
    size_t sentBytes = _server.streamFile(file, contentType);
    file.close();

    if (sentBytes != fileSize) {
        Serial.printf("[WEB] !!! ABBRUCH: Nur %u von %u Bytes gesendet (Verbindung getrennt?)\n", sentBytes, fileSize);
    } else {
        Serial.printf("[WEB] <<< ERFOLG: %s komplett gesendet (%u Bytes)\n", path.c_str(), sentBytes);
    }
}

// ----- Inverter tab -----

bool WebPortal::requireArg(const char* name) {
    if (_server.hasArg(name)) return true;
    _server.send(400, "application/json", String("{\"ok\":false,\"error\":\"missing '") + name + "'\"}");
    return false;
}

void WebPortal::handleInvQpiGet() {
    ProtocolIdResponse r;
    sendInverterQuery(_server, _inverter.device().queryProtocolId(r), r);
}

void WebPortal::handleInvQidGet() {
    SerialNumberResponse r;
    sendInverterQuery(_server, _inverter.device().querySerialNumber(r), r);
}

void WebPortal::handleInvQsidGet() {
    SerialNumberResponse r;
    sendInverterQuery(_server, _inverter.device().querySerialNumberExtended(r), r);
}

void WebPortal::handleInvQvfwGet() {
    FirmwareVersionResponse r;
    sendInverterQuery(_server, _inverter.device().queryMainFirmwareVersion(r), r);
}

void WebPortal::handleInvQvfw2Get() {
    FirmwareVersionResponse r;
    sendInverterQuery(_server, _inverter.device().querySccFirmwareVersion(r), r);
}

void WebPortal::handleInvQpiriGet() {
    RatingInfoResponse r;
    sendInverterQuery(_server, _inverter.device().queryRatingInfo(r), r);
}

void WebPortal::handleInvQflagGet() {
    FlagStatusResponse r;
    sendInverterQuery(_server, _inverter.device().queryFlagStatus(r), r);
}

void WebPortal::handleInvQmodGet() {
    DeviceModeResponse r;
    sendInverterQuery(_server, _inverter.device().queryDeviceMode(r), r);
}

void WebPortal::handleInvQpiwsGet() {
    WarningStatusResponse r;
    sendInverterQuery(_server, _inverter.device().queryWarningStatus(r), r);
}

void WebPortal::handleInvQdiGet() {
    DefaultSettingsResponse r;
    sendInverterQuery(_server, _inverter.device().queryDefaultSettings(r), r);
}

void WebPortal::handleInvQmchgcrGet() {
    ChargingCurrentOptionsResponse r;
    sendInverterQuery(_server, _inverter.device().queryMaxChargingCurrentOptions(r), r);
}

void WebPortal::handleInvQmuchgcrGet() {
    ChargingCurrentOptionsResponse r;
    sendInverterQuery(_server, _inverter.device().queryMaxUtilityChargingCurrentOptions(r), r);
}

void WebPortal::handleInvQmnGet() {
    ModelNameResponse r;
    sendInverterQuery(_server, _inverter.device().queryModelName(r), r);
}

void WebPortal::handleInvQgmnGet() {
    GeneralModelNameResponse r;
    sendInverterQuery(_server, _inverter.device().queryGeneralModelName(r), r);
}

void WebPortal::handleInvQbeqiGet() {
    BatteryEqualizationStatusResponse r;
    sendInverterQuery(_server, _inverter.device().queryBatteryEqualizationStatus(r), r);
}

void WebPortal::handleInvQpgsnGet() {
    uint8_t unit = _server.hasArg("unit") ? (uint8_t)_server.arg("unit").toInt() : 1;
    ParallelInfoResponse r;
    sendInverterQuery(_server, _inverter.device().queryParallelInfo(unit, r), r);
}

void WebPortal::handleInvSetFlagsGet() {
    // Every flag defaults to Unchanged if its arg is missing, so the
    // frontend could send just the ones it wants to flip - it currently
    // always sends all 8, but SetFlagsRequest supports either.
    auto flagArg = [this](const char* name) -> AxpertFlagState {
        if (!_server.hasArg(name)) return AxpertFlagState::Unchanged;
        return _server.arg(name).toInt() != 0 ? AxpertFlagState::Enabled : AxpertFlagState::Disabled;
    };

    SetFlagsRequest req{};
    req.silenceBuzzer = flagArg("silenceBuzzer");
    req.overloadBypass = flagArg("overloadBypass");
    req.lcdEscapeToDefault = flagArg("lcdEscapeToDefault");
    req.overloadRestart = flagArg("overloadRestart");
    req.overTemperatureRestart = flagArg("overTemperatureRestart");
    req.backlightOn = flagArg("backlightOn");
    req.alarmOnPrimarySourceInterrupt = flagArg("alarmOnPrimarySourceInterrupt");
    req.faultCodeRecord = flagArg("faultCodeRecord");

    sendInverterSetResult(_server, _inverter.device().setFlags(req));
}

void WebPortal::handleInvResetDefaultsGet() {
    // The web UI's own confirmation modal is the primary safeguard - this
    // just makes sure PF can't be triggered by a bare/accidental GET (a
    // stray link, a browser prefetch, ...).
    if (_server.arg("confirm") != "yes") {
        _server.send(400, "application/json", "{\"ok\":false,\"error\":\"confirmation missing\"}");
        return;
    }
    sendInverterSetResult(_server, _inverter.device().resetToDefaults());
}

void WebPortal::handleInvSetMaxChargingCurrentGet() {
    if (!requireArg("amps")) return;
    SetMaxChargingCurrentRequest req{0, (uint16_t)_server.arg("amps").toInt()};
    sendInverterSetResult(_server, _inverter.device().setMaxChargingCurrent(req));
}

void WebPortal::handleInvSetMaxUtilityChargingCurrentGet() {
    if (!requireArg("amps")) return;
    SetMaxUtilityChargingCurrentRequest req{0, (uint16_t)_server.arg("amps").toInt()};
    sendInverterSetResult(_server, _inverter.device().setMaxUtilityChargingCurrent(req));
}

void WebPortal::handleInvSetOutputSourcePriorityGet() {
    if (!requireArg("value")) return;
    SetOutputSourcePriorityRequest req{(AxpertOutputSourcePriority)_server.arg("value").toInt()};
    sendInverterSetResult(_server, _inverter.device().setOutputSourcePriority(req));
}

void WebPortal::handleInvSetBatteryVoltageBackToUtilityGet() {
    if (!requireArg("voltage")) return;
    SetBatteryVoltageBackToUtilityRequest req{_server.arg("voltage").toFloat()};
    sendInverterSetResult(_server, _inverter.device().setBatteryVoltageBackToUtility(req));
}

void WebPortal::handleInvSetChargerSourcePriorityGet() {
    if (!requireArg("value")) return;
    SetChargerSourcePriorityRequest req{(AxpertChargerSourcePriority)_server.arg("value").toInt()};
    sendInverterSetResult(_server, _inverter.device().setChargerSourcePriority(req));
}

void WebPortal::handleInvSetGridWorkingRangeGet() {
    if (!requireArg("value")) return;
    SetGridWorkingRangeRequest req{(AxpertInputVoltageRange)_server.arg("value").toInt()};
    sendInverterSetResult(_server, _inverter.device().setGridWorkingRange(req));
}

void WebPortal::handleInvSetBatteryTypeGet() {
    if (!requireArg("value")) return;
    SetBatteryTypeRequest req{(AxpertBatteryType)_server.arg("value").toInt()};
    sendInverterSetResult(_server, _inverter.device().setBatteryType(req));
}

void WebPortal::handleInvSetBatteryCutOffVoltageGet() {
    if (!requireArg("voltage")) return;
    SetBatteryCutOffVoltageRequest req{_server.arg("voltage").toFloat()};
    sendInverterSetResult(_server, _inverter.device().setBatteryCutOffVoltage(req));
}

void WebPortal::handleInvSetBatteryCvChargingVoltageGet() {
    if (!requireArg("voltage")) return;
    SetBatteryCvChargingVoltageRequest req{_server.arg("voltage").toFloat()};
    sendInverterSetResult(_server, _inverter.device().setBatteryCvChargingVoltage(req));
}

void WebPortal::handleInvSetBatteryFloatChargingVoltageGet() {
    if (!requireArg("voltage")) return;
    SetBatteryFloatChargingVoltageRequest req{_server.arg("voltage").toFloat()};
    sendInverterSetResult(_server, _inverter.device().setBatteryFloatChargingVoltage(req));
}

void WebPortal::handleInvSetBatteryEqualizationEnabledGet() {
    if (!requireArg("enabled")) return;
    SetBatteryEqualizationEnabledRequest req{_server.arg("enabled").toInt() != 0};
    sendInverterSetResult(_server, _inverter.device().setBatteryEqualizationEnabled(req));
}

void WebPortal::handleInvSetBatteryEqualizationTimeGet() {
    if (!requireArg("minutes")) return;
    SetBatteryEqualizationTimeRequest req{(uint16_t)_server.arg("minutes").toInt()};
    sendInverterSetResult(_server, _inverter.device().setBatteryEqualizationTime(req));
}

void WebPortal::handleInvSetBatteryEqualizationPeriodGet() {
    if (!requireArg("days")) return;
    SetBatteryEqualizationPeriodRequest req{(uint16_t)_server.arg("days").toInt()};
    sendInverterSetResult(_server, _inverter.device().setBatteryEqualizationPeriod(req));
}

void WebPortal::handleInvSetBatteryEqualizationVoltageGet() {
    if (!requireArg("voltage")) return;
    SetBatteryEqualizationVoltageRequest req{_server.arg("voltage").toFloat()};
    sendInverterSetResult(_server, _inverter.device().setBatteryEqualizationVoltage(req));
}

void WebPortal::handleInvSetBatteryEqualizationOverTimeGet() {
    if (!requireArg("minutes")) return;
    SetBatteryEqualizationOverTimeRequest req{(uint16_t)_server.arg("minutes").toInt()};
    sendInverterSetResult(_server, _inverter.device().setBatteryEqualizationOverTime(req));
}

void WebPortal::handleInvSetMaxChargingTimeAtCvGet() {
    if (!requireArg("minutes")) return;
    SetMaxChargingTimeAtCvRequest req{(uint16_t)_server.arg("minutes").toInt()};
    sendInverterSetResult(_server, _inverter.device().setMaxChargingTimeAtCv(req));
}

void WebPortal::handleInvIgnoreBuzzerGet() {
    sendInverterSetResult(_server, _buzzerIgnore.activateIgnore(_inverter));
}
