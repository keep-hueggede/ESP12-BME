# Stückliste — ESP-BME

Material für **einen** Sensorknoten. Verdrahtung und Werte: `Schaltplan.md`,
Software: `sbom.cdx.json`. „offen“ heißt: genaues Modell noch nicht festgelegt.

## Elektronik

| Pos. | Menge | Bauteil | Wert / Typ | Zweck |
|---|---|---|---|---|
| 1 | 1 | ESP32-H2-Board | Supermini, ESP32-H2FH4S, 4 MB Flash | Steuerung, Thread-Funk |
| 2 | 1 | BME280-Breakout | I²C, 3,3 V | Temperatur, Luftdruck, Luftfeuchte |
| 3 | 1 | CC1101-Modul | 433-MHz-Version, 8-polig | Empfang des Windsenders |
| 4 | 1 | Antenne | 17,3 cm Draht oder 433-MHz-Antenne | zu Pos. 3 |
| 5 | 2 | Schottky-Diode D1, D2 | 1N5819 | Rückstromschutz Panel, Entkopplung 5V-Pin |
| 6 | 1 | Widerstand | 22 Ω | R1, Ladestrom (in Reihe mit Pos. 7) |
| 7 | 1 | Widerstand | 10 Ω | R1, Ladestrom |
| 8 | 2 | Widerstand | 1 MΩ | Spannungsteiler an GP2 |
| 9 | 1 | Kondensator | 100 nF | Spannungsteiler an GP2 |

## Sensoren im Außenbereich

| Pos. | Menge | Bauteil | Wert / Typ | Zweck |
|---|---|---|---|---|
| 10 | 1 | Funk-Windsender | TFA 30.3251.10 | Windgeschwindigkeit und -richtung |
| 11 | 1 | Regenmesser | Wippe mit Umschaltkontakt, 0,45 mm je Kippung; Modell offen | Regenmenge |

## Stromversorgung

| Pos. | Menge | Bauteil | Wert / Typ | Zweck |
|---|---|---|---|---|
| 12 | 3 | NiMH-Akku | AA (HR6), Ansmann maxE 2500 mAh; im Schaltplan mit AAA gerechnet | Versorgung, keine Alkali-Batterien |
| 13 | 1 | Akkuhalter | 3-fach in Reihe, passend zu Pos. 12; Modell offen | |
| 14 | 1 | Solarpanel | 5 V, Mini; Modell offen | Laden der Akkus |

## Aufbau

| Pos. | Menge | Bauteil | Wert / Typ | Zweck |
|---|---|---|---|---|
| 15 | 1 | Lochrasterplatine | Größe offen | |
| 16 | 4 | Schraubklemme | 2-polig, Raster offen | Akku, Panel, 2× BME280 |
| 17 | 1 | Schraubklemme | 3-polig, Raster offen | Regenmesser |
| 18 | 1 | Gehäuse | kleine Elektro-Abzweigdose, Modell offen | |
| 19 | – | Silberdraht, Isolierschlauch | nach Bedarf | Verdrahtung |

## Optional

Von der Simulation in `Schaltplan.md` empfohlen oder für den Aufbau nützlich.

| Pos. | Menge | Bauteil | Wert / Typ | Zweck |
|---|---|---|---|---|
| O1 | 1 | PTC oder Sicherung | 250–500 mA | Kurzschlussschutz direkt am Akkuhalter |
| O2 | 1 | Widerstand | 1–10 kΩ | in der 3V3-Leitung zum Regenmesser (nasses Kabel) |
| O3 | 1 | Widerstand | 1 kΩ | in Reihe vor GP12 |
| O4 | 1 | Widerstand | 100 kΩ | Pull-down an GP12 (Regenmesser abgezogen) |
| O5 | 2 | Widerstand | 4,7 kΩ | I²C-Pull-ups, nur wenn der Breakout keine hat |
| O6 | 1 | Widerstand | 10 kΩ | Pull-up CC1101 CSN; ab Firmware 1.5.1 nicht nötig |
| O7 | – | Buchsenleisten | 2,54 mm | H2 und CC1101 steckbar |

## Empfänger (einmal je Anlage)

| Menge | Bauteil | Wert / Typ | Zweck |
|---|---|---|---|
| 1 | ESP32-C6-Board | SuperMini | Thread-Leader, Firmware: Repo `ESP12_Receiver` |
| 1 | Raspberry Pi | Modell offen | Collector (Repo `UART-DB-Collector`) |
| 3 | Leitung | TX, RX, GND | UART zwischen C6 und Pi |
