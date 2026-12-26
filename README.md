# PicoServo-ATTINY

(deutsche Version weiter unten)

**Version 1.3**

Brief description
----------------
This firmware runs on a Raspberry Pi Pico and controls up to 6 servos. It is part of the MobaLedLib project, uses two RGB LEDs of the LED bus (3 servos each) and behaves like the ATTiny modules, so the existing MobaLedLib macros can be used. Limits, speed and position of the servos are stored in flash.

### Connections

| GPIO | Function |
|---|---|
| 0 – 5 | servos |
| 15 | LED bus, data in |
| 14 | LED bus, data out |
| 13 | status LED |
| 8 | button for log output |

### Status LED

| Signal | Meaning |
|---|---|
| three flashes: green, blue, green | startup, different for each firmware |
| off | online, everything is fine |
| red, flashing slowly | no signal at data in |
| yellow, flashing | not all LEDs of this module are received |
| blue, flashing | faulty signal |
| yellow, white, blue | identification by `~MLLIDENT 1` |
| red, short flashes | flash can't be used or the last write failed |
| blue to red | setup of a servo: lowest to highest value, blinking near the end of the range |

### Servo setup

The setup is done with LED values of the servo channel:

| LED value | Function |
|---|---|
| 1 – 220 | position between the limits |
| 0 | switch the servo off, leave the setup |
| 225 / 230 / 235 | select servo 1 / 2 / 3 of the LED |
| 240 | set the limits, then move to the lower and after that to the upper position |
| 245 | store the limits and set the speed, 218 – 222 is the maximum speed |
| 250 | after 240 or 245: change the value with "buttons" |
| 254 | store |

The last position is used as upper limit. If the limits are set from high to low, they are ignored and the previous limits are kept.

### Serial commands (USB, 115200 baud)

| Command | Function |
|---|---|
| `~MLLINFO` | reports type, platform, hardware and version of the firmware |
| `~MLLIDENT 1` | status LED shows the identification signal for 3 seconds, each repetition extends the time |
| `~MLLIDENT 0` | stops the identification signal |

Log output: press the button shortly to select the log, long to switch it off. If it is pressed at startup, all logs are enabled.

### Build and installation

The project is built with [PlatformIO](https://platformio.org). The UF2 file is copied to the folder `firmware`:

    pio run -e PicoServo-Tiny

Press BOOTSEL while connecting the Pico and copy the UF2 file to the drive `RPI-RP2`. The stored configuration is kept.

### What's new in 1.3

- Servos: the stored maximum speed is used after a restart. Unusable limits aren't stored any longer. A value isn't ignored any longer after an interrupted movement.
- Incomplete or disturbed LED signals don't lead to a hang any longer.
- A failed write to the flash is shown by the status LED.
- Receiving serial commands doesn't block the firmware any longer. `~MLLINFO` additionally reports the hardware.
- The data stored by previous versions are still used.

### License

Business Source License 1.1, see `LICENSE.txt`.

---

Kurzbeschreibung
----------------
Diese Firmware läuft auf einem Raspberry Pi Pico und steuert bis zu 6 Servos. Sie ist Teil des MobaLedLib-Projekts, belegt zwei RGB LEDs im LED-Bus (je 3 Servos) und verhält sich wie die ATTiny-Module, die vorhandenen MobaLedLib-Makros können also verwendet werden. Grenzwerte, Geschwindigkeit und Position der Servos werden im Flash gespeichert.

### Anschlüsse

| GPIO | Funktion |
|---|---|
| 0 – 5 | Servos |
| 15 | LED-Bus, Dateneingang |
| 14 | LED-Bus, Datenausgang |
| 13 | Status-LED |
| 8 | Taster für Log-Ausgaben |

### Status-LED

| Anzeige | Bedeutung |
|---|---|
| drei Blitze: grün, blau, grün | Start, bei jeder Firmware anders |
| aus | online, alles in Ordnung |
| rot, langsam blinkend | kein Signal am Dateneingang |
| gelb, blinkend | es werden nicht alle LEDs dieses Moduls empfangen |
| blau, blinkend | fehlerhaftes Signal |
| gelb, weiß, blau | Identifizierung mit `~MLLIDENT 1` |
| rot, kurze Blitze | Flash nicht nutzbar oder letzter Schreibvorgang fehlgeschlagen |
| blau bis rot | Einrichten eines Servos: niedrigster bis höchster Wert, nahe den Enden blinkend |

### Servos einrichten

Eingerichtet wird mit LED-Werten auf dem Kanal des Servos:

| LED-Wert | Funktion |
|---|---|
| 1 – 220 | Position zwischen den Grenzwerten |
| 0 | Servo ausschalten, Einrichten beenden |
| 225 / 230 / 235 | Servo 1 / 2 / 3 der LED auswählen |
| 240 | Grenzwerte setzen, danach erst die untere, dann die obere Position anfahren |
| 245 | Grenzwerte speichern und Geschwindigkeit einstellen, 218 – 222 ist die höchste |
| 250 | nach 240 oder 245: Wert mit „Tasten“ ändern |
| 254 | speichern |

Die letzte Position gilt als oberer Grenzwert. Wird von oben nach unten eingestellt, werden die Werte verworfen und die bisherigen Grenzwerte bleiben erhalten.

### Serielle Kommandos (USB, 115200 Baud)

| Kommando | Funktion |
|---|---|
| `~MLLINFO` | meldet Typ, Plattform, Hardware und Version der Firmware |
| `~MLLIDENT 1` | Status-LED zeigt 3 Sekunden lang das Identifizierungssignal, jede Wiederholung verlängert |
| `~MLLIDENT 0` | beendet das Identifizierungssignal |

Log-Ausgaben: Taster kurz drücken wählt das Log aus, lang drücken schaltet es ab. Ist er beim Start gedrückt, sind alle Logs eingeschaltet.

### Bauen und installieren

Gebaut wird mit [PlatformIO](https://platformio.org). Die UF2-Datei wird in den Ordner `firmware` kopiert:

    pio run -e PicoServo-Tiny

Den Pico mit gedrückter BOOTSEL-Taste anschließen und die UF2-Datei auf das Laufwerk `RPI-RP2` kopieren. Die gespeicherte Konfiguration bleibt erhalten.

### Neu in 1.3

- Servos: Die gespeicherte höchste Geschwindigkeit gilt auch nach einem Neustart. Unbrauchbare Grenzwerte werden nicht mehr gespeichert. Nach einer abgebrochenen Bewegung wird ein Wert nicht mehr ignoriert.
- Unvollständige oder gestörte LED-Signale führen nicht mehr zum Hängenbleiben.
- Ein fehlgeschlagener Schreibvorgang im Flash wird von der Status-LED angezeigt.
- Der Empfang serieller Kommandos blockiert die Firmware nicht mehr. `~MLLINFO` meldet zusätzlich die Hardware.
- Die von früheren Versionen gespeicherten Daten werden weiter verwendet.

### Lizenz

Business Source License 1.1, siehe `LICENSE.txt`.
