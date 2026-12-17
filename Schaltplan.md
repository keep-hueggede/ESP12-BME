# Schaltplan — ESP-BME Wetterstation (ESP32-H2)

Verdrahtung der Sensoren am **ESP32-H2-Modul (Supermini-Bauform)**, passend zum
Sketch `ESP-BME.ino` (Thread + CoAP, Deep Sleep).

> **Alles, was an einem GPIO hängt, darf dort höchstens 3,3 V liefern.**
> Der ESP32-H2 ist nicht 5-V-tolerant. Sensoren und das CC1101-Funkmodul deshalb
> an **3V3** versorgen – nicht an 5V.

## Board-Pinbelegung

Draufsicht, USB-C oben. Gezählt wird je Leiste von oben nach unten.

```text
                    ┌───[USB-C]───┐
          GP24 [1]  │ TX       5V │ [1]  5V
          GP23 [2]  │ RX      GND │ [2]  GND        <- GND-Schiene
          GP0  [3]  │         3V3 │ [3]  3V3        <- 3V3-Schiene
          GP1  [4]  │        GP14 │ [4]  GP14       -> CC1101 CSN
          GP2  [5]  │        GP13 │ [5]  GP13       <- CC1101 MISO
CC1101 GDO0 GP3 [6] │        GP12 │ [6]  GP12       <- Regenmesser
BME280 SCL GP4 [7]  │        GP11 │ [7]  GP11       -> CC1101 MOSI
BME280 SDA GP5 [8]  │        GP10 │ [8]  GP10       -> CC1101 SCK
          GP8  [9]  │         GP9 │ [9]  GP9 (BOOT)
                    └─────────────┘
          Lötpads unten: GP26/GP27 (USB D-/D+), GP22, GP25
```

- **GP8** = Onboard-RGB-LED (WS2812), wird bei jedem Zyklus schwarz geschaltet.
- **GP9** = BOOT-Taster; **GP26/GP27** = USB – nicht belegen.
- **GP23/GP24** = UART0; die Konsole läuft über USB, die Pins bleiben frei.
- **GP2** misst die Batteriespannung über einen Teiler (`BATTERY_ENABLED`).

## Pin-Zuordnung

| Funktion | Pin | Leiste/Pos. | Anschluss |
|---|---|---|---|
| Versorgung 3,3 V | 3V3 | rechts 3 | BME280 VCC, CC1101 VCC, Regenmesser (Seite A) |
| Masse | GND | rechts 2 | alle Sensoren, CC1101 |
| I²C SCL | GP4 | links 7 | BME280 SCL |
| I²C SDA | GP5 | links 8 | BME280 SDA |
| Regenmesser | GP12 | rechts 6 | Wippe (weckt aus dem Deep Sleep) |
| CC1101 SCK | GP10 | rechts 8 | SPI-Takt |
| CC1101 MOSI (SI) | GP11 | rechts 7 | SPI-Daten zum Modul |
| CC1101 MISO (SO) | GP13 | rechts 5 | SPI-Daten vom Modul |
| CC1101 CSN | GP14 | rechts 4 | Chip Select |
| CC1101 GDO0 | GP3 | links 6 | demoduliertes 433-MHz-Signal |

## Sensoren

### BME280 (Temperatur, Luftdruck, Luftfeuchte)

- VCC → 3V3, GND → GND, SCL → GP4, SDA → GP5.
- Adresse **0x77** (SDO auf High) oder **0x76** (SDO auf Low); die Firmware probiert beide.
- Die meisten Breakouts haben 4,7-kΩ-Pull-ups onboard, sonst je 4,7 kΩ von SDA und SCL nach 3V3.

### Regenmesser (Wippe)

- Die Wippe schaltet GP12 zwischen **3V3 (Seite A)** und **GND (Seite B)** um.
- Jeder stabile Pegelwechsel (≥ 100 ms) zählt als Kippung = 0,45 mm.
- Kein Pull-up nötig; GP12 kann den Chip aus dem Deep Sleep wecken.

### Wind (TFA 30.3251.10 über CC1101, 433 MHz)

Der Funk-Windsender TFA 30.3251.10 (Protokoll LaCrosse TX141W) sendet etwa
alle 30 s Windrichtung und -geschwindigkeit auf 433,92 MHz. Ein CC1101-Modul
empfängt das Signal; der Sketch dekodiert es und sendet `wind` (m/s),
`winddir` (Grad, 0 = Nord) und `windbatlow` (1 = Batterie des Senders schwach).
Ohne empfangenes Paket fehlen diese Werte in der Meldung. Er koppelt sich nach einem RESET an den ersten gehörten
Sender und ignoriert danach fremde Sender.

```text
 ESP32-H2                 CC1101 (433-MHz-Version)
 3V3  (rechts 3) ──────── VCC
 GND  (rechts 2) ──────── GND
 GP10 (rechts 8) ──────── SCK / SCLK
 GP11 (rechts 7) ──────── MOSI / SI
 GP13 (rechts 5) ──────── MISO / SO
 GP14 (rechts 4) ──────── CSN
 GP3  (links 6)  ──────── GDO0
                          GDO2: frei lassen
                          ANT: 17,3 cm Draht oder 433-MHz-Antenne
```

- **VCC nur an 3V3.** Der CC1101 verträgt keine 5 V.
- Nach den Beschriftungen auf dem Modul verdrahten; die Reihenfolge der Pins
  unterscheidet sich je nach Modulvariante.
- Leitungen kurz halten (≤ 15 cm), die Antenne weg vom H2 und den Kabeln.
- Beim Aufwachen hört der Sketch bis zu 35 s auf ein Paket und legt das
  nächste Aufwachen kurz vor das nächste erwartete Paket.
- Die Konsole zeigt `CC1101 bereit` und je Zyklus `Windsender <id>: Richtung ...`.

## Stromversorgung

Im Betrieb aus **3x NiMH-AAA** (nur Akkus, keine Alkali-Batterien), geladen von
einem 5-V-Mini-Solarpanel. Zum Flashen zusätzlich USB-C einstecken.

```text
 Solar +  ── D1 1N5819 ── R1 33 Ω (22 Ω + 10 Ω) ──┬── Akku +  (VBAT, 3,0–4,2 V)
                                                   │
                                                   ├── D2 1N5819 ── 5V (rechts 1)
                                                   │
                                                   └── 1 MΩ ──┬── GP2 (links 5)
                                                              ├── 1 MΩ ─── GND
                                                              └── 100 nF ─ GND
 Solar −, Akku −  ─────────────────────────────────────────────────────── GND
```

- **D1** verhindert, dass sich die Akkus nachts über das Panel entladen.
- **R1** begrenzt den Ladestrom auf ca. 25–60 mA (Erhaltungsladung).
- **D2** hält die 5 V vom USB-Port von den Akkus fern.
- Der Onboard-Regler macht aus 3,5–5,5 V am 5V-Pin die 3V3-Schiene.
- Nur der 5V-Pin selbst verträgt 5 V; an die GPIOs gehört höchstens 3,3 V.
- Die Power-LED des Boards zieht dauernd 1–3 mA – für Batteriebetrieb auslöten.
- Unter 3,45 V meldet der Knoten nur noch alle 30 min und lädt kein Update.

Nachtbetrieb (ohne Solar) als BetterSPICE-Schaltung: `sim/h2-night.bsc`
(`bspice tran sim/h2-night.bsc --stop 900`). Ergebnis: mit guten Kontakten
bleibt die 3V3-Schiene bei 3,29 V. Ab ca. 5–6 Ω Übergangswiderstand im
Akkupfad fällt sie beim Senden unter 3,0 V, der H2 startet neu und meldet
nichts mehr. Den Stromzweig deshalb für draußen löten, nicht stecken.

### Simulation des ganzen Knotens

`sim/esp-bme-node.bsc` (BetterSPICE 1.2.0) enthält Tag und Nacht, den
GP2-Teiler, den Regenmesser an GP12 und die SCL-Leitung des BME280. Gespeichert
ist der Nachtfall; für den Tag `PV1 g = 1000` setzen. D1/D2 sind 1N5819 aus der
Bibliothek, Kennlinie an die Datenblattkurve angepasst (0,22 V bei 10 mA).
Akku 72 % geladen, 25 °C, sofern nicht anders angegeben.

| Fall | Ergebnis | Grenze |
|---|---|---|
| Tag: Panel / Ladestrom | 5,83 V, 51 mA; Akku +49 mA (≈ C/16) | – |
| Tag: 5V-Pin max. | 3,72 V | ≤ 5,5 V |
| Nacht: 3V3 min. (beim Senden) | 3,294 V; bei −20 °C 3,261 V | ≥ 3,0 V |
| Nacht: mittlerer Akkustrom | 6,3 mA (Ruhe 1,9 mA, davon Power-LED 1,26 mA) | – |
| GP2 beim Messen (8 Proben nach dem Funk) | 1,918 V → 3,837 V statt 3,850 V in Ruhe (−0,35 %) | 1,5–2,1 V |
| GP12 Seite A / Seite B / abgezogen | 3,30 V / 0,00 V / 1,65 V (undefiniert) | < 0,83 V oder > 2,48 V |
| SCL-Anstiegszeit 30–70 %, 100 pF | 361 ns mit 4,7 kΩ; 3,8 µs nur mit internem Pull-up | ≤ 1 µs |

Schwachstellen, nach Risiko geordnet (Fehleranalyse `fmea` und Sweeps):

1. **Übergangswiderstand im Akkupfad:** Ab ca. 4,2 Ω fällt die 3V3-Schiene
   beim Senden unter 3,0 V (Brownout-Schleife). Bei schwachem Akku
   (3,45 V = `BATTERY_LOW_V`) liegt sie schon mit guten Kontakten bei 2,998 V –
   dann gibt es keine Reserve mehr. Kälte verschärft das (D2 fällt beim
   Senden auf 0,44 V). Akkuhalter löten.
2. **Keine Sicherung:** Ein Kurzschluss am 5V-Pin (z. B. C1) zieht ca. 7 A aus
   den Zellen. Eine Sicherung oder einen PTC (250–500 mA) direkt am Akkuhalter
   einsetzen.
3. **Regenmesser-Kabel nass:** Werden Seite A und B gebrückt, wird 3V3 gegen
   GND kurzgeschlossen (Schiene 0,04 V, 0,5 A aus dem Akku). Der 1-kΩ-Widerstand
   vor GP12 schützt davor nicht. Einen Widerstand (1–10 kΩ) in die 3V3-Leitung
   zur Seite A setzen.
4. **Akkukontakt offen bei Sonne:** Das Panel allein trägt den Funk nicht
   (3V3 bricht auf 1,6–1,9 V ein). Im Leerlauf steigt der 5V-Pin auf 5,53 V und
   GP2 auf 2,86 V; in der Kälte liefert ein echtes Panel noch mehr Spannung.
5. **Regenmesser abgezogen:** GP12 schwebt mitten im verbotenen Bereich –
   zufällige Weckungen und Zählungen. Ein Pull-down (z. B. 100 kΩ) legt den
   Pegel fest.
6. **D1 durchlegiert:** Nachts fließen zusätzlich ca. 12 mA rückwärts durchs
   Panel – mehr als der ganze Knoten braucht.
7. **I²C ohne Pull-ups auf dem Breakout:** Die internen Pull-ups (≈ 45 kΩ) sind
   für 100 kHz zu schwach; dann je 4,7 kΩ nach 3V3 nachrüsten.

Nicht modelliert: Temperaturverhalten von Panel und NiMH-Zellen (Innenwiderstand
steigt in der Kälte), echte Lastspitzen des H2 (hier als Stromprofil).

## Prüfen vor dem Start

1. Mit dem Multimeter an **jedem belegten GPIO gegen GND**: höchstens 3,3 V.
2. 3V3 gegen GND: ca. 3,3 V; 5V gegen GND: ca. 4 V (Akkus) bzw. 5 V (USB);
   GP2 gegen GND: halbe Akkuspannung (ca. 1,8–2,1 V).
3. Nach RESET bleibt der Knoten 30 s wach – in diesem Fenster flashen und die
   Konsole lesen.
