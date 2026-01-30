// =================================================================
// Steuerung für Geschirrspülmaschine v4.6 (Finale Fehlerkorrekturen)
// Vollständig optimiert und komprimiert für Wemos ESP32 D1 Mini
// Webserver um manuelle Relaissteuerung erweitert
// =================================================================

#include <Wire.h>
#include <LiquidCrystal_PCF8574.h>
#include <LittleFS.h>
#include <math.h>
#include <WiFi.h>
#include <ArduinoOTA.h>

const char* ssid = "*****";
const char* password = "******";
WiFiServer webServer(80);

constexpr uint8_t LCD_ADDR = 0x27, LCD_COLS = 16, LCD_ROWS = 2;
constexpr uint8_t LCD_BACKLIGHT_ON = 255, LCD_BACKLIGHT_OFF = 0;

// Geänderte Taster-Pins für bessere Kompatibilität mit ESP32 D1 Mini
constexpr int PIN_PRG = 13;
constexpr int PIN_START = 14;
constexpr int PIN_ABBRUCH = 27;

// Geänderter Türsensor-Pin für bessere Kompatibilität
constexpr int NTC_PIN = 34;
constexpr int PIN_DURCHFLUSS = 4;
constexpr int PIN_TUER = 26;

// Wenn Umwälzpumpe separat vom Wassereinlass gesteuert werden soll:
// PIN_UMWAELZP = 17; Ansonsten PIN_UMWAELZP = PIN_WASSER_EIN (16) lassen.
//Dosierer=Pin5 , Heizung=Pin19, Wasser_Ein=Pin16,Wasser_AB=Pin18, UmwaelzPumpe=Pin17
constexpr int PIN_HEIZUNG = 19;
constexpr int PIN_WASSER_EIN = 16;
constexpr int PIN_UMWAELZP = 17; // Geändert, falls separat benötigt
constexpr int PIN_WASSER_ABL = 18;
constexpr int PIN_DOSIER = 5;

namespace NTC_Konstanten {
    constexpr float VCC = 3.3, ADC_MAX = 4095.0;
    constexpr float R_FEST = 10000.0;
    constexpr float BETA = 2896.0, R_NOMINAL = 45000.0, TEMP_NOMINAL_C = 30.0;
    constexpr float KELVIN_NULL = 273.15, TEMP_KORREKTUR_C = 7.0;
}
constexpr float HEIZUNG_MIN_TEMP = 40.0, HEIZUNG_MAX_TEMP = 65.0, HEIZUNG_HYSTERESE = 2.0;

constexpr unsigned long DEBOUNCE_ZEIT = 50, LCD_TIMEOUT_ZEIT = 30000, TEMP_ANZEIGE_INTERVALL_MS = 5000;
constexpr unsigned long MAX_SCHRITT_ZEIT_MS = 20 * 60 * 1000, RESET_HOLD_TIME_MS = 4000;
constexpr unsigned long DURCHFLUSS_FEHLER_VERZOEGERUNG_MS = 10000;
constexpr unsigned long WASSER_EINLAUF_DAUER = 90 * 1000, WASSER_ABLAUF_DAUER = 40 * 1000;
// Neue Konstanten für manuelle Steuerung
constexpr unsigned long MANUELL_WASSER_EIN_DAUER = WASSER_EINLAUF_DAUER; // Gleiche Dauer wie im Programm
constexpr unsigned long MANUELL_UMWAELZ_DAUER = 600000; // 10 Minuten für manuelle Umwälzung
constexpr unsigned long MANUELL_DOSIER_DAUER = 1000; // 1 Sekunde für Dosierkammer

enum RelaisIndex { R_HEIZUNG, R_WASSER_EIN, R_UMWAELZP, R_WASSER_ABL, R_DOSIER, R_ANZAHL_RELAIS, R_HEIZEN_AUF_TEMP };
const int relaisPins[] = {PIN_HEIZUNG, PIN_WASSER_EIN, PIN_UMWAELZP, PIN_WASSER_ABL, PIN_DOSIER};

const char* const anzeigeNamenRelais[] = {
    "Heizung", "Wasser Ein", "Umwaelzpump", "Wasser Abl", "Dosier"
};

struct Programmschritt { RelaisIndex relais; unsigned long zeit_ms; const char* anzeigeName; };

const Programmschritt PROG_NORMAL_ABLAUF[] PROGMEM = {
    {R_WASSER_EIN, WASSER_EINLAUF_DAUER, "Wasser Ein"}, {R_DOSIER, 1000, "Dosierkammer"},
    {R_HEIZEN_AUF_TEMP, 0, "Aufheizen"}, {R_UMWAELZP, 700000, "Hauptspuelen"}, 
    {R_WASSER_ABL, WASSER_ABLAUF_DAUER, "Abpumpen"}, {R_WASSER_EIN, WASSER_EINLAUF_DAUER, "Klarspuelen"}, 
    {R_UMWAELZP, 800000, "Klarspuelen"},{R_WASSER_ABL, WASSER_ABLAUF_DAUER, "Abpumpen"}
};
const Programmschritt PROG_ECO_ABLAUF[] PROGMEM = {
    {R_WASSER_EIN, WASSER_EINLAUF_DAUER, "Wasser Ein"}, {R_DOSIER, 1000, "Dosierkammer"},
    {R_HEIZEN_AUF_TEMP, 0, "Aufheizen"}, {R_UMWAELZP, 1200000, "Hauptspuelen"}, 
    {R_WASSER_ABL, WASSER_ABLAUF_DAUER, "Abpumpen"}, {R_WASSER_EIN, WASSER_EINLAUF_DAUER, "Klarspuelen"}, 
    {R_UMWAELZP, 900000, "Klarspuelen"},{R_WASSER_ABL, WASSER_ABLAUF_DAUER, "Abpumpen"}
};
const Programmschritt PROG_SCHNELL_ABLAUF[] PROGMEM = {
    {R_WASSER_EIN, WASSER_EINLAUF_DAUER, "Wasser Ein"}, {R_DOSIER, 1000, "Dosierkammer"},
    {R_HEIZEN_AUF_TEMP, 0, "Aufheizen"},
    {R_UMWAELZP, 420000, "Spuelen"}, {R_WASSER_ABL, WASSER_ABLAUF_DAUER, "Abpumpen"}
};
const Programmschritt PROG_KALT_ABLAUF[] PROGMEM = {
    {R_WASSER_EIN, WASSER_EINLAUF_DAUER, "Wasser Ein"}, {R_DOSIER, 1000, "Dosierkammer"},
    {R_UMWAELZP, 1500000, "Spuelen Kalt"}, {R_WASSER_ABL, WASSER_ABLAUF_DAUER, "Abpumpen"}
};
const Programmschritt PROG_VORSPUELEN_ABLAUF[] PROGMEM = {
    {R_WASSER_EIN, WASSER_EINLAUF_DAUER, "Vorspuelen"}, {R_DOSIER, 1000, "Dosierkammer"},
    {R_UMWAELZP, 800000, "Spuelen "},{R_WASSER_ABL, WASSER_ABLAUF_DAUER, "Abpumpen"}
};

struct Spuelprogramm { const char* name; const Programmschritt* schritte; const int anzahlSchritte; const float zielTemperatur; };
const Spuelprogramm PROGRAMME[] PROGMEM = {
    {"Normal", PROG_NORMAL_ABLAUF, sizeof(PROG_NORMAL_ABLAUF)/sizeof(PROG_NORMAL_ABLAUF[0]), 65.0},
    {"ECO", PROG_ECO_ABLAUF, sizeof(PROG_ECO_ABLAUF)/sizeof(PROG_ECO_ABLAUF[0]), 50.0},
    {"Schnell", PROG_SCHNELL_ABLAUF, sizeof(PROG_SCHNELL_ABLAUF)/sizeof(PROG_SCHNELL_ABLAUF[0]), 60.0},
    {"Kalt", PROG_KALT_ABLAUF, sizeof(PROG_KALT_ABLAUF)/sizeof(PROG_KALT_ABLAUF[0]), 0.0},
    {"Vorspuelen", PROG_VORSPUELEN_ABLAUF, sizeof(PROG_VORSPUELEN_ABLAUF)/sizeof(PROG_VORSPUELEN_ABLAUF[0]), 0.0}
};
constexpr int ANZAHL_PROGRAMME = sizeof(PROGRAMME) / sizeof(PROGRAMME[0]);

enum ProgrammStatus { WARTEND, LAUFEND, PAUSIERT, FEHLER, MANUELLES_ABPUMPEN, FERTIG, AUTO_ABPUMPEN_NACH_FEHLER, MANUELL_STEUERUNG };
struct MaschinenZustand {
    ProgrammStatus status; int programmIndex; int schrittIndex; bool fehlerNachNeustart; bool heizungAktiv;
    int manuellRelaisAktiv; // -1 = kein manuelles Relais, sonst RelaisIndex
    unsigned long manuellEndeZeit; // Endzeit für manuell gesteuerte Relais
} __attribute__((packed));
MaschinenZustand zustand = {WARTEND, 0, -1, false, false, -1, 0};

unsigned long schrittStartZeit = 0, keinDurchflussSeit = 0, lcdAnZeit = 0, letzteTempMessungZeit = 0;
float aktuelleTemperatur = -99.0;
bool lcdVerbunden = false;
const char* ZUSTAND_DATEI = "/zustand.dat";

LiquidCrystal_PCF8574 lcd(LCD_ADDR);

// --- Funktions-Prototypen ---
void saveState(); void loadState(); void resetState(); void geheZumNaechstenSchritt();
void aktualisiereAnzeige(); void alleRelaisAus(); bool checkLcd();
void updateLcd(const char* zeile1, const char* zeile2);
void relaisSteuerung(RelaisIndex relais, bool an); void starteSchritt(int schrittIndex);
void handleAutoAbpumpenNachFehler(unsigned long jetzt);
void handleProgrammablauf(unsigned long jetzt);
void handleManuellesAbpumpen(unsigned long jetzt);
void handleButtons(unsigned long jetzt); void handleWebServer();
float leseTemperatur(); const char* statusToString(ProgrammStatus status);
void handleManuelleRelaisSteuerung(RelaisIndex relais, bool an);


void setup() {
    Serial.begin(115200);
    Serial.println("\n--- Spülmaschinensteuerung ESP32 D1 Mini v4.6 ---");
    WiFi.mode(WIFI_STA); WiFi.begin(ssid, password);
    Serial.print("Verbinde mit WiFi");
    unsigned long wifiConnectStart = millis();
    while (WiFi.waitForConnectResult() != WL_CONNECTED && millis() - wifiConnectStart < 30000) { Serial.print("."); delay(500); }
    if (WiFi.status() == WL_CONNECTED) { Serial.println("\nWiFi verbunden, IP-Adresse: "); Serial.println(WiFi.localIP()); }
    else { Serial.println("\nWiFi-Verbindung fehlgeschlagen! Neustart in 5s..."); delay(5000); ESP.restart(); }

    ArduinoOTA.setHostname("esp32-spuelmaschine"); ArduinoOTA.begin(); Serial.println("OTA-Updates aktiviert.");
    webServer.begin(); Serial.println("Webserver gestartet.");
    Wire.begin(21, 22);

    if (!LittleFS.begin()) {
        Serial.println("Fehler beim Mounten von LittleFS! Formatiere & starte neu...");
        LittleFS.format(); delay(100); ESP.restart();
    } else { Serial.println("LittleFS erfolgreich gemountet."); }

    for (int i = 0; i < R_ANZAHL_RELAIS; i++) { pinMode(relaisPins[i], OUTPUT); digitalWrite(relaisPins[i], HIGH); }
    pinMode(PIN_PRG, INPUT_PULLUP); pinMode(PIN_START, INPUT_PULLUP); pinMode(PIN_ABBRUCH, INPUT_PULLUP);
    pinMode(PIN_TUER, INPUT_PULLUP); pinMode(PIN_DURCHFLUSS, INPUT_PULLUP); pinMode(NTC_PIN, INPUT);

    loadState();
    aktuelleTemperatur = leseTemperatur();

    if (zustand.status == FEHLER) {
        zustand.fehlerNachNeustart = true; zustand.status = AUTO_ABPUMPEN_NACH_FEHLER;
        schrittStartZeit = millis(); relaisSteuerung(R_WASSER_ABL, true); saveState();
        Serial.println("Vorheriger Fehlerzustand erkannt. Starte automatisches Abpumpen.");
    }
    aktualisiereAnzeige();
}

void loop() {
    unsigned long jetzt = millis(); // 'jetzt' hier deklarieren, damit es überall in loop sichtbar ist

    ArduinoOTA.handle(); handleWebServer();
    handleButtons(jetzt);

    if (jetzt - letzteTempMessungZeit >= TEMP_ANZEIGE_INTERVALL_MS) {
        letzteTempMessungZeit = jetzt; aktuelleTemperatur = leseTemperatur();
    }
    if (aktuelleTemperatur > HEIZUNG_MAX_TEMP && zustand.heizungAktiv) {
        relaisSteuerung(R_HEIZUNG, false); zustand.heizungAktiv = false; Serial.println("Heizung über Maximaltemperatur, ausgeschaltet.");
    }

    switch (zustand.status) {
        case LAUFEND: handleProgrammablauf(jetzt); break;
        case MANUELLES_ABPUMPEN: handleManuellesAbpumpen(jetzt); break;
        case AUTO_ABPUMPEN_NACH_FEHLER: handleAutoAbpumpenNachFehler(jetzt); break;
        case MANUELL_STEUERUNG: {
            if (zustand.manuellRelaisAktiv != -1) {
                // Nur Wasserzulauf überwachen, wenn Wasser Ein oder Umwälzpumpe läuft
                if (zustand.manuellRelaisAktiv == R_WASSER_EIN || zustand.manuellRelaisAktiv == R_UMWAELZP) {
                    if (digitalRead(PIN_DURCHFLUSS) == LOW) { keinDurchflussSeit = 0; }
                    else {
                        if (keinDurchflussSeit == 0) { keinDurchflussSeit = jetzt; }
                        if (jetzt - keinDurchflussSeit >= DURCHFLUSS_FEHLER_VERZOEGERUNG_MS) {
                            alleRelaisAus(); zustand.status = FEHLER; saveState();
                            Serial.println("Fehler: Kein Wasserdurchfluss bei manueller Steuerung!"); return;
                        }
                    }
                }
                if (jetzt >= zustand.manuellEndeZeit && zustand.manuellEndeZeit != 0) { // Relaiszeit abgelaufen und Endzeit gesetzt
                    relaisSteuerung((RelaisIndex)zustand.manuellRelaisAktiv, false);
                    zustand.manuellRelaisAktiv = -1;
                    zustand.manuellEndeZeit = 0;
                    zustand.status = WARTEND; // Zurück zum Wartend-Status
                    Serial.println("Manuelle Relaissteuerung beendet.");
                    saveState();
                }
            } else { // Fallback, falls manuellRelaisAktiv -1 ist, aber Status MANUELL_STEUERUNG
                zustand.status = WARTEND;
                Serial.println("Fehler in MANUELL_STEUERUNG: Kein aktives Relais gefunden.");
                saveState();
            }
            break;
        }
        default: break;
    }
    aktualisiereAnzeige();

    if (lcdAnZeit > 0 && (jetzt - lcdAnZeit > LCD_TIMEOUT_ZEIT)) {
        if(checkLcd()) { lcd.setBacklight(LCD_BACKLIGHT_OFF); Serial.println("LCD-Hintergrundbeleuchtung ausgeschaltet (Timeout)."); }
        lcdAnZeit = 0;
    }
}

void aktualisiereAnzeige() {
    char zeile1[LCD_COLS + 1] = "", zeile2[LCD_COLS + 1] = "";
    unsigned long aktuelleZeit = millis(); // 'millis()' hier holen

    switch (zustand.status) {
        case WARTEND:
            snprintf(zeile1, sizeof(zeile1), "Prog: %s", PROGRAMME[zustand.programmIndex].name);
            snprintf(zeile2, sizeof(zeile2), "Bereit  %2.0f%cC", aktuelleTemperatur, (char)223);
            break;
        case LAUFEND: {
            if (zustand.schrittIndex < 0 || zustand.schrittIndex >= PROGRAMME[zustand.programmIndex].anzahlSchritte) {
                strcpy(zeile1, "Fehler Schritt"); strcpy(zeile2, "Index ungueltig"); break;
            }
            const Spuelprogramm& prog = PROGRAMME[zustand.programmIndex];
            const Programmschritt& schritt = prog.schritte[zustand.schrittIndex];
            snprintf(zeile1, sizeof(zeile1), "%s", schritt.anzeigeName);
            if (schritt.relais == R_HEIZEN_AUF_TEMP) {
                snprintf(zeile2, sizeof(zeile2), "%2.0f%c -> %2.0f%c", aktuelleTemperatur, (char)223, prog.zielTemperatur, (char)223);
            } else {
                unsigned long schrittLaufzeit = aktuelleZeit - schrittStartZeit; // 'aktuelleZeit' verwenden
                long rest = (schritt.zeit_ms > schrittLaufzeit) ? (schritt.zeit_ms - schrittLaufzeit) / 1000 : 0;
                snprintf(zeile2, sizeof(zeile2), "Rest: %02ld:%02ld", rest / 60, rest % 60);
            }
            break;
        }
        case PAUSIERT: strcpy(zeile1, "PAUSE"); strcpy(zeile2, "Tuer offen!"); break;
        case FEHLER: strcpy(zeile1, "FEHLER"); if (zustand.fehlerNachNeustart) strcpy(zeile2, "Reset -> Start"); else strcpy(zeile2, "Zuleitung ZU"); break;
        case FERTIG: snprintf(zeile1, sizeof(zeile1), "Programm Fertig"); snprintf(zeile2, sizeof(zeile2), "Temp: %2.0f%cC", aktuelleTemperatur, (char)223); break;
        case AUTO_ABPUMPEN_NACH_FEHLER: case MANUELLES_ABPUMPEN: {
            long rest = (WASSER_ABLAUF_DAUER - (aktuelleZeit - schrittStartZeit)) / 1000; if(rest < 0) rest = 0; // 'aktuelleZeit' verwenden
            strcpy(zeile1, (zustand.status == MANUELLES_ABPUMPEN) ? "Man. Abpumpen" : "Fehler! Pumpt ab");
            snprintf(zeile2, sizeof(zeile2), "Rest: %ld s", rest);
            break;
        }
        case MANUELL_STEUERUNG: {
            if (zustand.manuellRelaisAktiv != -1) {
                long rest = (zustand.manuellEndeZeit > aktuelleZeit) ? (zustand.manuellEndeZeit - aktuelleZeit) / 1000 : 0; // 'aktuelleZeit' verwenden
                snprintf(zeile1, sizeof(zeile1), "Man: %s", anzeigeNamenRelais[zustand.manuellRelaisAktiv]);
                snprintf(zeile2, sizeof(zeile2), "Rest: %ld s", rest);
            } else {
                strcpy(zeile1, "Man. Steuerung"); strcpy(zeile2, "Inaktiv");
            }
            break;
        }
    }
    updateLcd(zeile1, zeile2);
}

bool checkLcd() {
    Wire.beginTransmission(LCD_ADDR);
    if (Wire.endTransmission() == 0) {
        if (!lcdVerbunden) { lcd.begin(LCD_COLS, LCD_ROWS); lcd.setBacklight(LCD_BACKLIGHT_ON); lcdAnZeit = millis(); lcdVerbunden = true; Serial.println("LCD verbunden und initialisiert."); }
        return true;
    } else {
        if (lcdVerbunden) { lcdVerbunden = false; Serial.println("LCD-Verbindung verloren."); }
        return false;
    }
}

void updateLcd(const char* zeile1, const char* zeile2) {
    static char letzteZeile1[LCD_COLS + 1] = ""; static char letzteZeile2[LCD_COLS + 1] = "";
    char buffer1[LCD_COLS + 1]; char buffer2[LCD_COLS + 1];
    snprintf(buffer1, sizeof(buffer1), "%-*s", LCD_COLS, zeile1);
    snprintf(buffer2, sizeof(buffer2), "%-*s", LCD_COLS, zeile2);

    if (strcmp(letzteZeile1, buffer1) != 0 || strcmp(letzteZeile2, buffer2) != 0) {
        if (!checkLcd()) return;
        if (strcmp(letzteZeile1, buffer1) != 0) { lcd.setCursor(0, 0); lcd.print(buffer1); strcpy(letzteZeile1, buffer1); }
        if (strcmp(letzteZeile2, buffer2) != 0) { lcd.setCursor(0, 1); lcd.print(buffer2); strcpy(letzteZeile2, buffer2); }
        lcd.setBacklight(LCD_BACKLIGHT_ON); lcdAnZeit = millis();
    }
}

void alleRelaisAus() {
    for (int i = 0; i < R_ANZAHL_RELAIS; i++) { digitalWrite(relaisPins[i], HIGH); }
    zustand.heizungAktiv = false;
    zustand.manuellRelaisAktiv = -1; // Auch manuelles Relais deaktivieren
    zustand.manuellEndeZeit = 0;
    Serial.println("Alle Relais ausgeschaltet.");
}

void relaisSteuerung(RelaisIndex relais, bool an) {
    if (relais < R_ANZAHL_RELAIS) {
        digitalWrite(relaisPins[relais], an ? LOW : HIGH);
        Serial.printf("Relais %d (%s) geschaltet: %s\n", relaisPins[relais], anzeigeNamenRelais[relais], an ? "AN" : "AUS");
    } else { Serial.printf("Fehler: Ungültiger Relais-Index %d\n", relais); }
}

void geheZumNaechstenSchritt() {
    if (zustand.schrittIndex != -1 && PROGRAMME[zustand.programmIndex].schritte[zustand.schrittIndex].relais < R_ANZAHL_RELAIS) {
        relaisSteuerung(PROGRAMME[zustand.programmIndex].schritte[zustand.schrittIndex].relais, false);
    }
    if (zustand.heizungAktiv) { relaisSteuerung(R_HEIZUNG, false); zustand.heizungAktiv = false; }

    zustand.schrittIndex++;
    if (zustand.schrittIndex >= PROGRAMME[zustand.programmIndex].anzahlSchritte) {
        zustand.status = FERTIG; zustand.schrittIndex = -1; alleRelaisAus(); Serial.println("Programm beendet: FERTIG.");
    } else { starteSchritt(zustand.schrittIndex); }
    saveState();
}

void starteSchritt(int schrittIndex) {
    if (zustand.programmIndex >= ANZAHL_PROGRAMME || schrittIndex < 0 || schrittIndex >= PROGRAMME[zustand.programmIndex].anzahlSchritte) {
        Serial.println("Fehler: Versuch, einen ungültigen Schritt zu starten."); return;
    }
    zustand.schrittIndex = schrittIndex; schrittStartZeit = millis();
    const Programmschritt& neuerSchritt = PROGRAMME[zustand.programmIndex].schritte[schrittIndex];
    if (neuerSchritt.relais < R_ANZAHL_RELAIS) { relaisSteuerung(neuerSchritt.relais, true); }
    if (neuerSchritt.relais == R_WASSER_EIN) { keinDurchflussSeit = 0; }
    zustand.heizungAktiv = (neuerSchritt.relais == R_HEIZEN_AUF_TEMP);
    Serial.printf("Starte Schritt: '%s' (Programm: '%s')\n", neuerSchritt.anzeigeName, PROGRAMME[zustand.programmIndex].name);
}

void handleProgrammablauf(unsigned long jetzt) {
    if (digitalRead(PIN_TUER) == HIGH) {
        alleRelaisAus(); zustand.status = PAUSIERT; saveState(); Serial.println("Programm pausiert: Tür offen!"); return;
    }
    if (zustand.programmIndex < 0 || zustand.programmIndex >= ANZAHL_PROGRAMME ||
        zustand.schrittIndex < 0 || zustand.schrittIndex >= PROGRAMME[zustand.programmIndex].anzahlSchritte) {
        Serial.println("Kritischer Fehler: Ungültiger Programm-/Schrittindex im Programmablauf.");
        alleRelaisAus(); zustand.status = FEHLER; saveState(); delay(2000); ESP.restart(); return;
    }
    const Spuelprogramm& aktuellesProgramm = PROGRAMME[zustand.programmIndex];
    const Programmschritt& aktuellerSchritt = aktuellesProgramm.schritte[zustand.schrittIndex];

    if ((jetzt - schrittStartZeit) >= MAX_SCHRITT_ZEIT_MS) {
        alleRelaisAus(); zustand.status = FEHLER; saveState(); Serial.println("Fehler: Maximale Schrittzeit überschritten! Neustart...");
        delay(2000); ESP.restart();
    }
    if (aktuellerSchritt.relais == R_HEIZEN_AUF_TEMP) {
        if (aktuelleTemperatur >= aktuellesProgramm.zielTemperatur) {
            Serial.printf("Zieltemperatur %2.0f°C erreicht. Gehe zum nächsten Schritt.\n", aktuellesProgramm.zielTemperatur); geheZumNaechstenSchritt();
        } else {
            if (aktuelleTemperatur < aktuellesProgramm.zielTemperatur - HEIZUNG_HYSTERESE) {
                if (!zustand.heizungAktiv) { relaisSteuerung(R_HEIZUNG, true); zustand.heizungAktiv = true; Serial.println("Heizung AN."); }
            } else {
                if (zustand.heizungAktiv) { relaisSteuerung(R_HEIZUNG, false); zustand.heizungAktiv = false; Serial.println("Heizung AUS (Hysterese)."); }
            }
        }
    } else {
        if (aktuellerSchritt.relais == R_WASSER_EIN) {
            if (digitalRead(PIN_DURCHFLUSS) == LOW) { keinDurchflussSeit = 0; }
            else {
                if (keinDurchflussSeit == 0) { keinDurchflussSeit = jetzt; }
                if (jetzt - keinDurchflussSeit >= DURCHFLUSS_FEHLER_VERZOEGERUNG_MS) {
                    alleRelaisAus(); zustand.status = FEHLER; saveState(); Serial.println("Fehler: Kein Wasserdurchfluss erkannt!"); return;
                }
            }
        }
        if ((jetzt - schrittStartZeit) >= aktuellerSchritt.zeit_ms) {
            Serial.printf("Schritt '%s' beendet. Gehe zum nächsten Schritt.\n", aktuellerSchritt.anzeigeName); geheZumNaechstenSchritt();
        }
    }
}

void handleAutoAbpumpenNachFehler(unsigned long jetzt) {
    if (jetzt - schrittStartZeit >= WASSER_ABLAUF_DAUER) {
        relaisSteuerung(R_WASSER_ABL, false); zustand.status = FEHLER; saveState();
        Serial.println("Automatisches Abpumpen nach Fehler beendet. Maschine im FEHLER-Status.");
    }
}

void handleManuellesAbpumpen(unsigned long jetzt) {
    if (jetzt - schrittStartZeit >= WASSER_ABLAUF_DAUER) {
        relaisSteuerung(R_WASSER_ABL, false); zustand.status = FERTIG; zustand.schrittIndex = -1; saveState();
        Serial.println("Manuelles Abpumpen beendet. Maschine im FERTIG-Status.");
    }
}

void handleButtons(unsigned long jetzt) {
    static unsigned long lastDebounceTime = 0;
    static int lastPrgState = HIGH, lastStartState = HIGH, lastAbbruchState = HIGH;
    static unsigned long resetStartTime = 0;
    if (jetzt - lastDebounceTime > DEBOUNCE_ZEIT) {
        int prgState = digitalRead(PIN_PRG); int startState = digitalRead(PIN_START); int abbruchState = digitalRead(PIN_ABBRUCH);
        if (zustand.status == WARTEND || zustand.status == FERTIG) {
            if (prgState == LOW && abbruchState == LOW) {
                if (resetStartTime == 0) { resetStartTime = jetzt; }
                else if (jetzt - resetStartTime >= RESET_HOLD_TIME_MS) { Serial.println("Reset-Kombination erkannt. Starte Reset..."); resetState(); return; }
            } else { resetStartTime = 0; }
        }
        if (resetStartTime != 0) { lastDebounceTime = jetzt; return; }

        if (prgState == LOW && lastPrgState == HIGH) {
            if (zustand.status == WARTEND || zustand.status == FERTIG) {
                zustand.programmIndex = (zustand.programmIndex + 1) % ANZAHL_PROGRAMME; zustand.schrittIndex = -1;
                Serial.printf("Programm gewählt: %s\n", PROGRAMME[zustand.programmIndex].name); saveState();
            }
        }
        if (startState == LOW && lastStartState == HIGH) {
            if (zustand.fehlerNachNeustart || zustand.status == FEHLER) {
                zustand.fehlerNachNeustart = false; zustand.status = WARTEND;
                Serial.println("Fehlerstatus durch START-Taste gelöscht. Maschine im WARTEND-Status."); saveState();
            } else if (zustand.status == WARTEND) {
                if (digitalRead(PIN_TUER) == LOW) {
                    zustand.status = LAUFEND; starteSchritt(0);
                    Serial.printf("Programm '%s' gestartet.\n", PROGRAMME[zustand.programmIndex].name); saveState();
                } else { Serial.println("Start nicht möglich: Tür ist offen!"); updateLcd("Fehler", "Tuer ist offen!"); }
            } else if (zustand.status == PAUSIERT) {
                if (digitalRead(PIN_TUER) == LOW) {
                    zustand.status = LAUFEND;
                    if (PROGRAMME[zustand.programmIndex].schritte[zustand.schrittIndex].relais < R_ANZAHL_RELAIS) {
                         relaisSteuerung(PROGRAMME[zustand.programmIndex].schritte[zustand.schrittIndex].relais, true);
                    }
                    Serial.println("Programm fortgesetzt."); saveState();
                } else { Serial.println("Fortsetzen nicht möglich: Tür ist offen!"); updateLcd("Fehler", "Tuer ist offen!"); }
            }
        }
        if (abbruchState == LOW && lastAbbruchState == HIGH) {
            if (zustand.status == AUTO_ABPUMPEN_NACH_FEHLER) { Serial.println("Abbruch während Auto-Abpumpen. Erzwinge Reset."); resetState(); return; }
            alleRelaisAus();
            if (zustand.status == LAUFEND || zustand.status == PAUSIERT || zustand.status == MANUELLES_ABPUMPEN || zustand.status == MANUELL_STEUERUNG) { // Auch bei MANUELL_STEUERUNG abbrechen
                zustand.status = WARTEND; zustand.schrittIndex = -1; Serial.println("Programm abgebrochen. Maschine im WARTEND-Status.");
            } else {
                zustand.status = MANUELLES_ABPUMPEN; schrittStartZeit = millis(); relaisSteuerung(R_WASSER_ABL, true);
                Serial.println("Manuelles Abpumpen gestartet.");
            }
            saveState();
        }
        lastPrgState = prgState; lastStartState = startState; lastAbbruchState = abbruchState; lastDebounceTime = jetzt; // Korrektur: lastDebbruchState -> lastDebounceTime
    }
}

void saveState() {
    File file = LittleFS.open(ZUSTAND_DATEI, "w");
    if (!file) { Serial.println("Fehler: Konnte Statusdatei nicht zum Schreiben öffnen."); return; }
    file.write((uint8_t*)&zustand, sizeof(zustand)); file.close(); Serial.println("Status gespeichert.");
}

void loadState() {
    if (LittleFS.exists(ZUSTAND_DATEI)) {
        File file = LittleFS.open(ZUSTAND_DATEI, "r");
        if (file) {
            if (file.read((uint8_t*)&zustand, sizeof(zustand)) != sizeof(zustand)) {
                Serial.println("Warnung: Gelesene Statusdatei ist nicht die erwartete Größe. Setze Standardzustand.");
                zustand = {WARTEND, 0, -1, false, false, -1, 0}; // Auch neue Felder initialisieren
            }
            file.close(); Serial.println("Status geladen.");
        } else { Serial.println("Fehler: Konnte Statusdatei nicht zum Lesen öffnen."); }
    } else { Serial.println("Statusdatei nicht gefunden. Initialisiere Standardstatus."); }
}

void resetState() {
    alleRelaisAus();
    if (checkLcd()) { updateLcd("Speicher Reset", "Neustart..."); }
    if (!LittleFS.remove(ZUSTAND_DATEI)) {
        if (checkLcd()) updateLcd("Fehler", "Reset fehlg.");
        Serial.println("Fehler: Konnte Statusdatei nicht entfernen (Reset fehlgeschlagen).");
    } else { Serial.println("Statusdatei erfolgreich entfernt."); }
    delay(2000); ESP.restart();
}

const char* statusToString(ProgrammStatus status) {
    switch (status) {
        case WARTEND: return "Wartend"; case LAUFEND: return "Laufend"; case PAUSIERT: return "Pausiert";
        case FEHLER: return "FEHLER"; case MANUELLES_ABPUMPEN: return "Manuelles Abpumpen";
        case FERTIG: return "Fertig"; case AUTO_ABPUMPEN_NACH_FEHLER: return "Autom. Abpumpen n. Fehler";
        case MANUELL_STEUERUNG: return "Manuell Steuerung";
        default: return "Unbekannt";
    }
}

void handleManuelleRelaisSteuerung(RelaisIndex relais, bool an) {
    alleRelaisAus(); // Alle anderen Relais ausschalten
    if (an) {
        relaisSteuerung(relais, true);
        zustand.manuellRelaisAktiv = relais;
        zustand.status = MANUELL_STEUERUNG;
        unsigned long dauer = 0;
        switch (relais) {
            case R_WASSER_EIN: dauer = MANUELL_WASSER_EIN_DAUER; break;
            case R_UMWAELZP: dauer = MANUELL_UMWAELZ_DAUER; break;
            case R_DOSIER: dauer = MANUELL_DOSIER_DAUER; break;
            case R_WASSER_ABL: dauer = WASSER_ABLAUF_DAUER; break; // Abpumpen hat auch feste Dauer
            case R_HEIZUNG: dauer = 0; break; // Heizung läuft unbegrenzt, bis ausgeschaltet oder Temp erreicht
            default: dauer = 0; break; // Unendliche Dauer, muss manuell ausgeschaltet werden
        }
        if (dauer > 0) {
            zustand.manuellEndeZeit = millis() + dauer;
            Serial.printf("Manuelles Relais %s AN für %lu ms.\n", anzeigeNamenRelais[relais], dauer);
        } else {
            zustand.manuellEndeZeit = 0; // Kein automatisches Abschalten (manuell AUS erforderlich)
            Serial.printf("Manuelles Relais %s AN (unbegrenzt).\n", anzeigeNamenRelais[relais]);
        }
    } else {
        alleRelaisAus(); // Relais ausschalten und Status zurücksetzen
        zustand.status = WARTEND;
        Serial.printf("Manuelles Relais %s AUS.\n", anzeigeNamenRelais[relais]);
    }
    saveState();
}


void handleWebServer() {
    WiFiClient client = webServer.accept(); if (!client) { return; }
    unsigned long clientTimeout = millis() + 1000;
    while (!client.available() && millis() < clientTimeout) { delay(1); }

    if (client.available()) {
        String request = client.readStringUntil('\r'); client.flush(); Serial.println("HTTP Request: " + request);
        
        // --- Relais-Steuerung über /relay?id=<index>&state=<on/off> ---
        if (request.indexOf("GET /relay?") != -1) {
            int id = request.substring(request.indexOf("id=") + 3).toInt();
            bool state = request.indexOf("state=on") != -1;
            if (id >= 0 && id < R_ANZAHL_RELAIS) {
                handleManuelleRelaisSteuerung((RelaisIndex)id, state);
                client.println(F("HTTP/1.1 200 OK"));
                client.println(F("Content-type:text/html"));
                client.println(F("Connection: close"));
                client.println();
                client.print(F("<html><body>Relais gesteuert. <a href='/control'>Zurück</a></body></html>"));
            } else {
                client.println(F("HTTP/1.1 400 Bad Request"));
                client.println(F("Content-type:text/plain"));
                client.println(F("Connection: close"));
                client.println();
                client.print(F("Ungueltige Relais-ID."));
            }
            client.stop(); return;
        }
        // --- /control Seite für manuelle Steuerung ---
        else if (request.indexOf("GET /control") != -1) {
            String html = F("<!DOCTYPE html><html><head><title>Relais Steuerung</title><meta name='viewport' content='width=device-width, initial-scale=1.0;'></head><body><h1>Manuelle Relais Steuerung</h1>");
            for (int i = 0; i < R_ANZAHL_RELAIS; i++) {
                html += String(anzeigeNamenRelais[i]);
                html += F(": <a href='/relay?id="); html += i; html += F("&state=on'><button>AN</button></a> ");
                html += F("<a href='/relay?id="); html += i; html += F("&state=off'><button>AUS</button></a><br><br>");
            }
            html += F("<hr><a href='/'>Zurück zum Status</a></body></html>");
            client.println(F("HTTP/1.1 200 OK")); client.println(F("Content-type:text/html")); client.println("Content-Length: " + String(html.length())); client.println(F("Connection: close")); client.println(); client.print(html);
            client.stop(); return;
        }
        // --- /delete-Route (Reset-Funktion) ---
        else if (request.indexOf("GET /delete") != -1) {
            String html; html.reserve(200); html = F("<!DOCTYPE html><html><head><title>Reset</title><meta http-equiv='refresh' content='5;url=/'></head><body><h1>Befehl empfangen!</h1><p>Maschine startet in 5s neu...</p></body></html>");
            client.println(F("HTTP/1.1 200 OK")); client.println(F("Content-type:text/html")); client.println("Content-Length: " + String(html.length())); client.println(F("Connection: close")); client.println(); client.print(html);
            delay(200); client.stop(); resetState(); return;
        }
        // --- /download-Route (Log-Download) ---
        else if (request.indexOf("GET /download") != -1) {
            String content; content.reserve(200); content = F("GSP Log\r\nUptime: "); content += String(millis() / 1000); content += F("s\r\nStatus: "); content += statusToString(zustand.status);
            content += F("\r\nProgramm: "); content += PROGRAMME[zustand.programmIndex].name; content += F("\r\nSchritt: "); content += String(zustand.schrittIndex);
            content += F("\r\nTemperatur: "); content += String(aktuelleTemperatur, 1); content += F(" C\r\n");
            client.println(F("HTTP/1.1 200 OK")); client.println(F("Content-Type: text/plain")); client.println(F("Content-Disposition: attachment; filename=\"gsp_log.txt\"")); client.println("Content-Length: " + String(content.length())); client.println(F("Connection: close")); client.println(); client.print(content);
        }
        // --- Standard-Route (Statusseite) ---
        else {
            String html; html.reserve(700); html = F("<!DOCTYPE html><html><head><title>GSP Status</title><meta http-equiv='refresh' content='10'></head><body><h1>GSP Status</h1><p><b>Programm:</b> ");
            html += PROGRAMME[zustand.programmIndex].name; html += F("</p><p><b>Zustand:</b> "); html += statusToString(zustand.status);
            if (zustand.status == LAUFEND && zustand.schrittIndex != -1) { html += " (" + String(PROGRAMME[zustand.programmIndex].schritte[zustand.schrittIndex].anzeigeName) + ")"; }
            else if (zustand.status == MANUELL_STEUERUNG && zustand.manuellRelaisAktiv != -1) { html += " (Manuell: " + String(anzeigeNamenRelais[zustand.manuellRelaisAktiv]) + ")"; }
            html += F("</p><p><b>Temperatur:</b> "); html += String(aktuelleTemperatur, 1); html += F(" &deg;C</p><p><b>IP:</b> "); html += WiFi.localIP().toString();
            html += F("</p><hr><a href='/download'>Log laden</a> | <a href='/delete' onclick='return confirm(\"Reset?\");'>Reset</a> | <a href='/control'>Relais Steuern</a></body></html>");
            client.println(F("HTTP/1.1 200 OK")); client.println(F("Content-type:text/html")); client.println("Content-Length: " + String(html.length())); client.println(F("Connection: close")); client.println(); client.print(html);
        }
    } client.stop();
}

float leseTemperatur() {
    using namespace NTC_Konstanten;
    int adc_val = analogRead(NTC_PIN);
    if (adc_val < 1 || adc_val > (ADC_MAX - 1)) { Serial.println("Warnung: Ungültiger ADC-Wert für NTC! Sensorproblem?"); return -99.9; }
    float V_out = (adc_val * VCC) / ADC_MAX;
    float R_ntc = R_FEST * (VCC / V_out - 1.0);
    float temp_k = 1.0 / (1.0 / (TEMP_NOMINAL_C + KELVIN_NULL) + log(R_ntc / R_NOMINAL) / BETA);
    return (temp_k - KELVIN_NULL) + TEMP_KORREKTUR_C;
}