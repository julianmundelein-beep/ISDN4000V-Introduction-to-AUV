#!/usr/bin/env python3
"""Gefuehrter Trockentest am Tisch: Thruster-Verkabelung und Greifer.

Nach einem Neuaufbau: prueft, ob jeder Thruster am richtigen Ausgang haengt und
in die richtige Richtung laeuft, und sucht die Greifstellung des Greifers.
Jeder Schritt startet erst nach Enter; die Thruster laufen je 1 s mit wenig
Schub. Die Antworten stehen danach in trockentest_ergebnis.json.

    python3.13 trockentest.py                  alles
    python3.13 trockentest.py --nur greifer    nur der Greifer
    python3.13 trockentest.py --nur thruster --level 250

Steuerprogramm vorher beenden: Die Bridge nimmt nur eine Verbindung an.
ROV fest auf dem Tisch, Propeller frei, Haende weg von den Thrustern.
"""
import argparse
import json
import time
from pathlib import Path

from predive_check import RovLink, collect_sens

BOLD, GREEN, RED, RESET = "\033[1m", "\033[32m", "\033[31m", "\033[0m"


def thruster_steps(level: int):
    h = level // 2
    return [
        ("vorwaerts", f"C,{level},0,0,0",
         "ALLE VIER waagerechten Thruster laufen und blasen schraeg nach HINTEN"),
        ("auf", f"C,0,0,0,{level}",
         "die BEIDEN SENKRECHTEN Thruster laufen und blasen nach UNTEN"),
        ("linke Seite", f"C,{h},0,{h},0",
         "nur VORNE LINKS und HINTEN LINKS laufen, beide blasen schraeg nach hinten"),
        ("rechte Seite", f"C,{h},0,{-h},0",
         "nur VORNE RECHTS und HINTEN RECHTS laufen, beide blasen schraeg nach hinten"),
        ("vorderes Paar", f"C,0,{h},{h},0",
         "nur die beiden VORDEREN laufen: vorne links blaest nach hinten, vorne rechts nach vorn"),
        ("hinteres Paar", f"C,0,{h},{-h},0",
         "nur die beiden HINTEREN laufen: hinten rechts blaest nach hinten, hinten links nach vorn"),
    ]


def test_thrusters(link: RovLink, level: int, seconds: float) -> list:
    print(f"\n{BOLD}Teil 1: Thruster{RESET} (je {seconds:.0f} s, Schub {level / 10:.0f} %)")
    print("Haende weg von den Propellern. q = abbrechen.\n")
    results = []
    for name, command, expected in thruster_steps(level):
        print(f"{BOLD}{name}{RESET}: erwartet: {expected}")
        while True:
            answer = input("  Enter = starten (s = ueberspringen, q = abbrechen) ").strip().lower()
            if answer in ("q", "s"):
                break
            collect_sens(link, seconds, drive=command)
            link.send("STOP")
            answer = input("  Stimmt das? j = ja, n = nein, w = wiederholen: ").strip().lower()
            if answer != "w":
                break
        if answer == "q":
            results.append({"schritt": name, "ergebnis": "abgebrochen"})
            break
        if answer == "s":
            results.append({"schritt": name, "ergebnis": "uebersprungen"})
            continue
        entry = {"schritt": name, "befehl": command, "ergebnis": "ok" if answer in ("j", "") else "falsch"}
        if entry["ergebnis"] == "falsch":
            entry["beobachtung"] = input("  Was ist stattdessen passiert (welcher lief, wohin blies er)? ").strip()
            print(f"  {RED}notiert{RESET}")
        else:
            print(f"  {GREEN}ok{RESET}")
        results.append(entry)
    return results


def servo(link: RovLink, output: int, us: int) -> None:
    answer = link.ask(f"SERVO,{output},{us}", "OK SERVO", wait=0.6)
    if answer is None:
        print(f"  {RED}keine Antwort auf SERVO - alte Bridge auf dem Pi? (bash flash_via_pi.sh){RESET}")


def test_gripper(link: RovLink, output: int, open_us: int, start_us: int, limit_us: int) -> dict:
    print(f"\n{BOLD}Teil 2: Greifer{RESET} (Servo an S{output})")
    input("  Finger weg vom Greifer. Enter = ganz oeffnen ")
    servo(link, output, open_us)
    time.sleep(0.8)
    ok_open = input("  Ist der Greifer ganz offen? j/n: ").strip().lower() in ("j", "")
    print("  Jetzt den Ball zwischen die Backen halten (dort, wo die Mulden sind).")
    print("  Enter = 50 weiter zu   - = 50 zurueck   Zahl = direkt anfahren   f = fertig (Ball eingeschlossen)   q = abbrechen")
    us = start_us
    grip = None
    while True:
        answer = input(f"  [{us} us] ").strip().lower()
        if answer == "q":
            break
        if answer == "f":
            grip = us
            break
        if answer == "-":
            us = max(open_us, us - 50)
        elif answer.isdigit():
            us = max(open_us, min(limit_us, int(answer)))
        else:
            if us + 50 > limit_us:
                print(f"  Grenze {limit_us} us erreicht (Schutz fuer den Servo). Weiter nur mit Zahl und --grenze.")
                continue
            us += 50
        servo(link, output, us)
    result = {"offen_us": open_us, "offen_ok": ok_open, "greif_us": grip}
    if grip is not None:
        print("  Probe: am Ball ziehen. Er darf nicht herausrutschen.")
        result["ball_haelt"] = input("  Haelt der Ball? j/n: ").strip().lower() in ("j", "")
        input("  Enter = Greifer wieder oeffnen (Ball festhalten) ")
        servo(link, output, open_us)
    return result


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--host", default="192.168.2.2")
    parser.add_argument("--tcp-port", type=int, default=5005)
    parser.add_argument("--nur", choices=("thruster", "greifer"), help="nur einen Teil ausfuehren")
    parser.add_argument("--level", type=int, default=500, help="Fahrbefehl der Thruster (von 1000)")
    parser.add_argument("--dauer", type=float, default=1.0, help="Laufzeit je Schritt in Sekunden")
    parser.add_argument("--grip-output", type=int, default=7)
    parser.add_argument("--grip-open", type=int, default=500)
    parser.add_argument("--start", type=int, default=900, help="ab hier wird in 50er-Schritten geschlossen")
    parser.add_argument("--grenze", type=int, default=1400, help="weiter schliesst der Test nicht")
    args = parser.parse_args()

    link = RovLink(args.host, args.tcp_port)
    result = {"zeit": time.strftime("%Y-%m-%d %H:%M"), "level": args.level}
    try:
        if args.nur != "greifer":
            result["thruster"] = test_thrusters(link, max(50, min(500, args.level)), args.dauer)
        if args.nur != "thruster":
            result["greifer"] = test_gripper(link, args.grip_output, args.grip_open, args.start, args.grenze)
    except (KeyboardInterrupt, EOFError):
        print("\nabgebrochen")
        result["abgebrochen"] = True
    finally:
        link.close()
        path = Path(__file__).resolve().parent / "trockentest_ergebnis.json"
        path.write_text(json.dumps(result, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
        print(f"\nErgebnis gespeichert: {path.name}")
        wrong = [t["schritt"] for t in result.get("thruster", []) if t.get("ergebnis") == "falsch"]
        if "thruster" in result:
            print(f"Thruster: {RED + 'falsch bei: ' + ', '.join(wrong) + RESET if wrong else GREEN + 'alle geprueften Schritte ok' + RESET}")
        if result.get("greifer", {}).get("greif_us"):
            print(f"Greifstellung: {result['greifer']['greif_us']} us")


if __name__ == "__main__":
    main()
