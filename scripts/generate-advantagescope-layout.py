#!/usr/bin/env python3
"""Build the Sharks training layout using the AdvantageScope 26.0.1 layout schema.

The preset uses only supported native Robot, Ghost, Trajectory and Discrete Fields.
It intentionally leaves the field asset selection to the installed AdvantageScope.
"""
import argparse
import json
from pathlib import Path
from uuid import UUID

ROOT = "NT:/AdvantageKit/RealOutputs/Inserir/"
DEST = Path(__file__).resolve().parents[1] / "dashboards/advantagescope/Sharks-2027-2D.json"


def source(path, log_type, kind, options, visible=True):
    return {"type": kind, "logKey": ROOT + path, "logType": log_type,
            "visible": visible, "options": options}


def path(key, color, visible=True, bold=False):
    return source("2D/" + key, "Pose2d[]", "trajectory",
                  {"color": color, "size": "bold" if bold else "normal"}, visible)


def discrete(key, kind, color):
    return source("Graficos/" + key, kind, "stripes", {"color": color})


def tab(kind, title, controller, number, height):
    return {"type": kind, "title": title, "controller": controller,
            "controllerUUID": str(UUID(int=number)), "renderer": None,
            "controlsHeight": height}


def render_layout():
    field = [
        source("2D/Robo/Fisico", "Pose2d", "robot", {"bumpers": "#ff0000"}),
        source("2D/Robo/Odometria", "Pose2d", "ghost", {"color": "#00ffff"}),
        path("SGL/CameraFOV", "#00ffff"),
        path("SGL/Rastro", "#00ffff", visible=False),
        path("SGL/Alvo/Circulo/001", "#ff0000"),
        path("SGL/Alvo/Direcao", "#ff0000", visible=False),
        path("Autonomo/Trajetoria", "#ff00ff"),
        source("2D/Autonomo/PoseAlvo", "Pose2d[]", "ghost",
               {"color": "#ff00ff"}, False),
    ]
    for group, color in [
        ("Fuels/Circulos", "#ffff00"),
        ("SGL/Visiveis/Circulos", "#00ff00"),
        ("SGL/Memoria/Circulos", "#ff8c00"),
    ]:
        field.extend(path(f"{group}/{i:03d}", color) for i in range(1, 7))
    graphs = [
        discrete("SGL/Visiveis", "Number", "#3b875a"),
        discrete("SGL/Memoria", "Number", "#e48b32"),
        discrete("SGL/TempoBusca_s", "Number", "#2b66a2"),
        discrete("SGL/AlvoID", "Number", "#af2437"),
        discrete("SGL/Estado", "String", "#80588e"),
        discrete("SGL/CameraFresh", "Boolean", "#858584"),
        discrete("Simulacao/QuantidadeFuels", "Number", "#e5b31b"),
    ]
    base = "/AdvantageKit/RealOutputs/Inserir"
    return {"version": "26.0.1", "hubs": [{
        "x": 50, "y": 50, "width": 1280, "height": 900,
        "state": {"sidebar": {"width": 275, "expanded": [
            "/AdvantageKit", "/AdvantageKit/RealOutputs", base, base + "/2D",
            base + "/2D/Robo", base + "/2D/Fuels", base + "/2D/Fuels/Circulos",
        ]}, "tabs": {"selected": 0, "tabs": [
            tab(2, "Sharks | Campo 2D", {"sources": field, "orientation": 0, "size": "medium"}, 9199, 300),
            tab(1, "Sharks | SGL", {"leftSources": [], "rightSources": [], "discreteSources": graphs}, 9200, 230),
        ]}}
    }], "satellites": []}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true", help="verify checked-in preset")
    args = parser.parse_args()
    expected = json.dumps(render_layout(), indent=2, ensure_ascii=False) + "\n"
    if args.check:
        if not DEST.exists() or DEST.read_text() != expected:
            raise SystemExit("AdvantageScope preset is out of date; regenerate it.")
        print("AdvantageScope preset matches its generator.")
    else:
        DEST.parent.mkdir(parents=True, exist_ok=True)
        DEST.write_text(expected)
        print(DEST)
