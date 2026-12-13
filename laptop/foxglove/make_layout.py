#!/usr/bin/env python3
"""Baut das Foxglove-Layout fuer das ROV neu (braucht das Paket foxglove-sdk).

    python3.13 foxglove/make_layout.py

Schreibt zwei Dateien mit demselben Inhalt:
    ROV-Layout.json      Format, das die App mit "Export..." selbst schreibt
                         (Layouts -> Import from file...)
    ROV-Layout-v1.json   neueres Format des SDK-Moduls foxglove.layouts

Aendern: hier die Panels anpassen und neu laufen lassen, oder das Layout in der App
umbauen und dort mit "Export..." sichern.
"""
import json
import os

import foxglove.layouts as fl

RED, GREEN, YELLOW, GREY, BLUE = "#c62828", "#2e7d32", "#f9a825", "#555555", "#1565c0"


def indicator(title: str, path: str, on_label: str, off_label: str, colour: str = GREEN) -> fl.IndicatorPanel:
    return fl.IndicatorPanel(title=title, config=fl.IndicatorConfig(
        path=path, style="background", fallback_color=GREY, fallback_label=off_label,
        rules=[fl.IndicatorRule(raw_value="true", operator="=", color=colour, label=on_label)]))


def plot(title: str, series: list, window_s: float = 60.0) -> fl.PlotPanel:
    return fl.PlotPanel(title=title, config=fl.PlotConfig(
        paths=[fl.PlotSeries(value=value, label=label, color=colour, enabled=True, timestamp_method="receiveTime")
               for value, label, colour in series],
        following_view_width=window_s, show_legend=True, legend_display="floating", is_synced=True))


def button(text: str, service: str, payload: dict = None, colour: str = BLUE) -> fl.ServiceCallPanel:
    return fl.ServiceCallPanel(title=text, config=fl.ServiceCallConfig(
        service_name=service, request_payload=json.dumps(payload or {}), editing_mode=False,
        button_text=text, button_color=colour, timeout_seconds=5))


def teleop(title: str, up, down, left, right) -> fl.TeleopPanel:
    def key(spec):
        return fl.TeleopButton(field=spec[0], value=spec[1])
    return fl.TeleopPanel(title=title, config=fl.TeleopConfig(
        topic="/cmd_vel", publish_rate=10, up_button=key(up), down_button=key(down), left_button=key(left),
        right_button=key(right), stop_button=fl.TeleopButton(field="linear-x", value=0),
        auto_send_stop_on_release=True))


def row(*items) -> fl.SplitContainer:
    return fl.SplitContainer(direction="row", items=[fl.SplitItem(proportion=p, content=c) for p, c in items])


def column(*items) -> fl.SplitContainer:
    return fl.SplitContainer(direction="column", items=[fl.SplitItem(proportion=p, content=c) for p, c in items])


def build() -> fl.Layout:
    camera = fl.ImagePanel(title="Kamera", config=fl.ImageConfig(image_mode=fl.ImageModeConfig(
        image_topic="/camera/image", annotations={"/camera/annotations": fl.ImageAnnotationSettings(visible=True)})))
    depth = plot("Tiefe in m", [("/rov/state.depth", "Tiefe", "#4fc3f7"), ("/rov/state.hold_depth", "Soll", "#ffb300")])
    course = plot("Kurs in Grad", [("/rov/state.yaw", "Kurs", "#81c784"), ("/rov/state.hold_yaw", "Soll", "#ffb300")])
    status = row(
        (1, indicator("ARMED", "/rov/state.armed", "ARMED", "DISARMED", YELLOW)),
        (1, indicator("Verbindung", "/rov/state.connected", "ROV da", "kein ROV")),
        (1, indicator("Tiefe halten", "/rov/state.hold_depth_on", "Tiefe haelt", "Tiefe frei")),
        (1, indicator("Kurs halten", "/rov/state.hold_yaw_on", "Kurs haelt", "Kurs frei")),
        (1, indicator("Automatik", "/rov/auto.active", "AUTOMATIK", "Hand", BLUE)))
    texts = row(
        (1, fl.RawMessagesPanel(title="Automatik", config=fl.RawMessagesConfig(topic_path="/rov/auto", font_size=14))),
        (1, fl.RawMessagesPanel(title="Tags (Task 1)", config=fl.RawMessagesConfig(topic_path="/vision/sequence",
                                                                                 font_size=14))))
    attitude = fl.ThreeDeePanel(title="Lage", config=fl.ThreeDeeConfig(
        follow_tf="rov", follow_mode="follow-position",
        topics={"/rov/scene": fl.BaseRendererSceneUpdateTopicSettings(visible=True)},
        camera_state=fl.ThreeDeeCameraState(distance=2.2, phi=60, theta_offset=30, perspective=True),
        layers={"gitter": fl.BaseRendererGridLayerSettings(
            layer_id="foxglove.Grid", instance_id="gitter", label="Gitter 1 m", visible=True, frame_id="welt",
            size=10, divisions=10, color="#5c6bc0", order=1)}))
    buttons = column(
        (1, row((1, button("1 Tags lesen", "rov/automatik", {"taste": "1"})),
                (1, button("2 Ball greifen", "rov/automatik", {"taste": "2"})),
                (1, button("3 Transit", "rov/automatik", {"taste": "3"})))),
        (1, row((1, button("4 Ablegen", "rov/automatik", {"taste": "4"})),
                (1, button("5 Tor 1", "rov/automatik", {"taste": "5"})),
                (1, button("6 Anfahrt + Tags", "rov/automatik", {"taste": "6"})),
                (1, button("Automatik AUS", "rov/automatik_aus", colour=RED)))),
        (1, row((1, button("B Ablegen n. Bild", "rov/automatik", {"taste": "b"})),
                (1, button("V Tor n. Bild", "rov/automatik", {"taste": "v"})),
                (1, button("U Transit+Ablegen", "rov/automatik", {"taste": "u"})),
                (1, button("0 Kette", "rov/automatik", {"taste": "0"})))),
        (1, row((1, button("Tiefe halten", "rov/tiefe_halten", colour=GREEN)),
                (1, button("Kurs halten", "rov/kurs_halten", colour=GREEN)),
                (1, button("DISARM", "rov/disarm", colour=RED)))),
        (1, row((1, button("7 Kal. 1,5 s", "rov/automatik", {"taste": "7"}, GREY)),
                (1, button("8 Kal. 3 s", "rov/automatik", {"taste": "8"}, GREY)),
                (1, button("9 Kal. 6 s", "rov/automatik", {"taste": "9"}, GREY)))),
        (1, row((1, button("Nullen (Z)", "rov/nullen", colour=GREY)),
                (1, button("Tags neu", "tags/neu", colour=GREY)),
                (1, button("Foto", "kamera/foto", colour=GREY)),
                (1, button("Serie an/aus", "kamera/serie", colour=GREY)))))
    drive = row(
        (1, teleop("Vor/Zurueck, Drehen", ("linear-x", 0.5), ("linear-x", -0.5), ("angular-z", 0.5), ("angular-z", -0.5))),
        (1, teleop("Auf/Ab, Seitwaerts", ("linear-z", 0.5), ("linear-z", -0.5), ("linear-y", 0.5), ("linear-y", -0.5))))
    history = column(
        (1, plot("Fahrbefehl (-1000..1000)", [("/rov/command.surge", "vor", "#4fc3f7"), ("/rov/command.sway", "seit", "#81c784"),
                                              ("/rov/command.yaw", "drehen", "#ffb300"), ("/rov/command.heave", "auf", "#e57373")])),
        (1, plot("Bild: Ball und Tag (Pixel)", [("/vision/detections.ball_r", "Ball-Radius", "#fff176"),
                                                 ("/vision/detections.tag_size", "Tag-Groesse", "#f06292")])),
        (1, fl.StateTransitionsPanel(title="Automatik-Zustand", config=fl.StateTransitionsConfig(
            paths=[fl.StateTransitionsSeries(value="/rov/auto.state", label="Zustand", timestamp_method="receiveTime"),
                   fl.StateTransitionsSeries(value="/rov/command.source", label="wer faehrt",
                                             timestamp_method="receiveTime")], is_synced=True))))
    tabs = fl.TabContainer(tabs=[
        fl.TabItem(title="Lage", content=attitude),
        fl.TabItem(title="Bedienen", content=buttons),
        fl.TabItem(title="Fahren", content=drive),
        fl.TabItem(title="Werte", content=fl.ParametersPanel(title="autonomie.json")),
        fl.TabItem(title="Verlauf", content=history),
        fl.TabItem(title="Roh", content=fl.RawMessagesPanel(title="Zustand", config=fl.RawMessagesConfig(topic_path="/rov/state"))),
    ])
    log = fl.LogPanel(title="Meldungen", config=fl.LogConfig(topic_to_render="/log", show_time=True, show_name=True))
    return fl.Layout(content=row(
        (58, column((5, camera), (2, row((1, depth), (1, course))))),
        (42, column((0.8, status), (1.4, texts), (4.2, tabs), (1.8, log)))))


# -- Umsetzen in das Format, das die App exportiert --------------------------------------
CLASSIC_TYPE = {"ThreeDee": "3D", "ServiceCall": "CallService", "Log": "RosOut"}


def to_classic(layout: dict) -> dict:
    """SDK-Format (version 1, Baum aus split/tabs/panel) -> configById + Mosaik-Baum."""
    config_by_id: dict = {}
    counter = {"n": 0}

    def node(item: dict):
        if item["type"] == "panel":
            counter["n"] += 1
            panel_id = f"{CLASSIC_TYPE.get(item['panelType'], item['panelType'])}!rov{counter['n']:02d}"
            config = dict(item.get("config") or {})
            if item.get("title"):
                config["foxglovePanelTitle"] = item["title"]
            config_by_id[panel_id] = config
            return panel_id
        if item["type"] == "tabs":
            counter["n"] += 1
            panel_id = f"Tab!rov{counter['n']:02d}"
            config_by_id[panel_id] = {"activeTabIdx": item.get("selectedTabIndex", 0),
                                      "tabs": [{"title": t["title"], "layout": node(t["content"])} for t in item["tabs"]]}
            return panel_id
        if item["type"] == "split":
            return split(item["direction"], item["items"])
        raise ValueError(f"unbekannter Baustein {item['type']}")

    def split(direction: str, items: list):
        if len(items) == 1:
            return node(items[0]["content"])
        total = sum(i.get("proportion", 1) for i in items)
        return {"direction": direction, "first": node(items[0]["content"]), "second": split(direction, items[1:]),
                "splitPercentage": round(100.0 * items[0].get("proportion", 1) / total, 2)}

    tree = node(layout["content"])
    return {"configById": config_by_id, "globalVariables": {}, "userNodes": {},
            "playbackConfig": {"speed": 1}, "layout": tree}


def main() -> None:
    here = os.path.dirname(os.path.abspath(__file__))
    new = json.loads(build().to_json())
    for name, data in (("ROV-Layout-v1.json", new), ("ROV-Layout.json", to_classic(new))):
        with open(os.path.join(here, name), "w", encoding="utf-8") as fh:
            json.dump(data, fh, indent=2, ensure_ascii=False)
            fh.write("\n")
        print("geschrieben:", name)


if __name__ == "__main__":
    main()
