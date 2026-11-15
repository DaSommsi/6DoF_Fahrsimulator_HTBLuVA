"""Structured legal & safety documents for HEXADRIVE visitor check-in (HTBLuVA Salzburg)."""

from typing import Any, Dict


def getLegalDocuments(settings: Dict[str, Any]) -> Dict[str, Dict[str, Any]]:
    """Builds complete German legal, liability, and participation terms parameterized by active settings."""
    minHeightCm = int(settings.get("minHeightCm", 100))
    maxWeightKg = int(settings.get("maxWeightKg", 120))

    return {
        "teilnahme": {
            "slug": "teilnahme",
            "title": "Teilnahmebedingungen & Sicherheitshinweise",
            "subtitle": "HEXADRIVE 6DoF Stewart Motion System · HTBLuVA Salzburg",
            "sections": [
                {
                    "heading": "1. Körpergröße, Alter & Gewicht",
                    "paragraphs": [
                        (
                            f"Die reguläre Nutzung des Simulators ist ab einer Körpergröße von {minHeightCm} cm "
                            f"(empfohlen ab 14 Jahren) bis zu einem maximalen Körpergewicht von {maxWeightKg} kg freigegeben."
                        ),
                        (
                            f"Wichtiger Hinweis für jüngere bzw. kleinere Gäste: Eine Teilnahme unter {minHeightCm} cm "
                            "Körpergröße oder unter 14 Jahren ist möglich, sofern ein Erziehungsberechtigter vor Ort "
                            "ausdrücklich zustimmt, während der gesamten Fahrt am Stand anwesend bleibt und das "
                            "Standpersonal die sichere Sitz- und Gurtposition bestätigt (bei Bedarf mit angepasstem/sanftem Bewegungsprofil)."
                        ),
                    ],
                },
                {
                    "heading": "2. Gesundheitliche Eignung (6DoF-Bewegungsplattform)",
                    "paragraphs": [
                        (
                            "Die sechsachsige Bewegungsplattform erzeugt reale Kipp-, Nick-, Roll- und Hubbewegungen "
                            "sowie schnelle Lastwechsel. Eine Teilnahme ist aus Sicherheitsgründen ausgeschlossen bei:"
                        ),
                    ],
                    "bullets": [
                        "bestehender Schwangerschaft,",
                        "akuten Herz-Kreislauf-Erkrankungen oder bekanntem Bluthochdruck-Risiko,",
                        "akuten Rücken-, Bandscheiben-, Nacken- oder Wirbelsäulenbeschwerden,",
                        "Gleichgewichtsstörungen, schwerer Reiseübelkeit oder Epilepsie,",
                        "Einfluss von Alkohol, Medikamenten mit Beeinträchtigung der Fahrtüchtigkeit oder anderen berauschenden Mitteln.",
                    ],
                },
                {
                    "heading": "3. Sicherheitsregeln am Simulator-Cockpit",
                    "bullets": [
                        "Vor Fahrtantritt ist der Sicherheitsgurt zwingend korrekt anzulegen und während der gesamten Fahrt geschlossen zu halten.",
                        "Hände und Arme bleiben im Cockpit-Bereich; lose Gegenstände (Handys, Schlüssel, Brillen ohne Sicherung) dürfen nicht lose im Sitz mitgeführt werden.",
                        "Das Betreten oder Verlassen der Plattform darf erst erfolgen, nachdem die Plattform in die untere Einstiegsposition gefahren ist und das Standpersonal die Freigabe erteilt hat.",
                        "Den Anweisungen des HTBLuVA-Standpersonals ist jederzeit Folge zu leisten; bei Unwohlsein ist sofort Handzeichen zu geben (Hardware-Not-Aus stoppt die Anlage verzögerungsfrei).",
                    ],
                },
            ],
        },
        "haftung": {
            "slug": "haftung",
            "title": "Haftungsausschluss & Eigenverantwortung",
            "subtitle": "HEXADRIVE 6DoF Rennsimulator · HTBLuVA Salzburg",
            "sections": [
                {
                    "heading": "1. Nutzung auf eigene Verantwortung",
                    "paragraphs": [
                        (
                            "Die Benutzung des 6DoF-Rennsimulators HTBLuVA Salzburg erfolgt freiwillig und auf "
                            "eigene Verantwortung. Mit dem Check-in bestätigt der Teilnehmer (bzw. bei Minderjährigen "
                            "oder Personen unter der regulären Mindestgröße der begleitende Erziehungsberechtigte), die "
                            "Sicherheits- und Teilnahmebedingungen gelesen, verstanden und erfüllt zu haben."
                        ),
                    ],
                },
                {
                    "heading": "2. Haftungsbeschränkung",
                    "paragraphs": [
                        (
                            "Schadenersatzansprüche gegenüber dem Betreiber (HTBLuVA Salzburg sowie beteiligte "
                            "Projektbetreuer, Schülerinnen und Schüler) aus leichter Fahrlässigkeit sind "
                            "ausgeschlossen, soweit keine Verletzung von Leben, Körper oder Gesundheit auf "
                            "vorsätzlichem oder grob fahrlässigem Verhalten beruht."
                        ),
                        (
                            "Für den Verlust oder die Beschädigung mitgebrachter persönlicher Gegenstände "
                            "(z. B. Smartphones, Uhren, Schmuck, Brillen) wird keine Haftung übernommen."
                        ),
                    ],
                },
                {
                    "heading": "3. Ausschluss bei Regelverstoß",
                    "paragraphs": [
                        (
                            "Das Standpersonal behält sich vor, Fahrten aus Sicherheitsgründen vorzeitig "
                            "abzubrechen oder Personen bei Nichteinhaltung der Sicherheitsanweisungen von der "
                            "Nutzung auszuschließen."
                        ),
                    ],
                },
            ],
        },
        "dsgvo": {
            "slug": "dsgvo",
            "title": "Datenschutzbestimmungen (DSGVO-Information)",
            "subtitle": "Virtuelles Warteschlangen- & Leaderboard-System · HTBLuVA Salzburg",
            "sections": [
                {
                    "heading": "1. Verantwortliche Stelle & Zweck der Verarbeitung",
                    "paragraphs": [
                        (
                            "Dieses Warteschlangensystem dient der fairen, digitalen Organisation von Messe- und "
                            "Besucherfahrten am 6DoF-Fahrsimulator der HTBLuVA Salzburg sowie der optionalen "
                            "Anzeige von Rundenzeiten auf dem Stand-Leaderboard."
                        ),
                    ],
                },
                {
                    "heading": "2. Welche Daten werden verarbeitet?",
                    "bullets": [
                        "Pflichtangabe (öffentlich auf Ticket, Stand-TV & Bestenliste): Dein gewählter Nickname sowie Ticketnummer, Status und ggf. erzielte Rundenzeit.",
                        "Freiwillige Angaben (nicht öffentlich): Falls du optional Telefonnummer oder E-Mail-Adresse angibst, sind diese ausschließlich im passwortgeschützten Admin-Leitstand für das Standpersonal einsehbar (z. B. bei Rückfragen) und erscheinen niemals auf dem Stand-TV.",
                        "Technische Kurzzeit-Metadaten: Zeitstempel von Check-in/Fahrt, lokale Sitzungs-ID (Browser localStorage) sowie ggf. IP-Adresse zur Missbrauchs- und Spam-Abwehr.",
                    ],
                },
                {
                    "heading": "3. Speicherdauer & automatische Anonymisierung",
                    "paragraphs": [
                        (
                            "Alle freiwilligen Kontaktdaten (E-Mail-Adresse und Telefonnummer) werden spätestens "
                            "nach Veranstaltungsende über die integrierte DSGVO-Anonymisierungsfunktion des "
                            "Systems unwiderruflich gelöscht bzw. anonymisiert."
                        ),
                        (
                            "Du kannst dein Warteschlangen-Ticket jederzeit selbst über den Button 'Aus Liste austragen' "
                            "auf deinem Live-Ticker stornieren oder das Standpersonal um sofortige Entfernung bitten."
                        ),
                    ],
                },
            ],
        },
    }
