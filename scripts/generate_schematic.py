#!/usr/bin/env python3
"""
Unified Schematic Generator, SVG Renderer, and ERC Verifier for the
RP2040-Zero 3-Channel High-Side PWM Light Controller (AOD21357 P-MOSFET + L7805).

Single source of truth:
  - Emits valid KiCad 8 (.kicad_sch + .kicad_pro) with embedded lib_symbols
  - Emits synchronized, publication-grade schematic.svg
  - Parses and verifies exact pin-to-wire netlist connectivity (ERC)
"""

from __future__ import annotations

import json
import math
import os
import re
import uuid
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, List, Optional, Tuple


# Deterministic UUIDs so regenerated schematics produce clean git diffs
_UUID_NS = uuid.UUID("a4b9c2d1-7e3f-4c8b-9a1d-204021357000")


def det_uuid(key: str) -> str:
    return str(uuid.uuid5(_UUID_NS, key))


def snap(v: float) -> float:
    return round(v, 4)


def fmt(v: float) -> str:
    s = f"{v:.4f}".rstrip("0").rstrip(".")
    return "0" if s in ("", "-0") else s


def esc_kicad(s: str) -> str:
    return s.replace("\\", "\\\\").replace('"', '\\"')


def esc_svg(s: str) -> str:
    return (
        s.replace("&", "&amp;")
        .replace("<", "&lt;")
        .replace(">", "&gt;")
        .replace('"', "&quot;")
    )


# ---------------------------------------------------------------------------
# Symbol Library Primitives (local coordinates: +X right, +Y UP per KiCad)
# ---------------------------------------------------------------------------

@dataclass
class PinDef:
    number: str
    name: str
    x: float
    y: float
    angle: int  # 0=right, 90=up, 180=left, 270=down (direction pin points INTO body)
    length: float = 2.54
    etype: str = "passive"  # input, output, bidirectional, power_in, power_out, passive
    hide_name: bool = False
    hide_num: bool = False


@dataclass
class GraphicPrim:
    kind: str  # "rect", "poly", "circle", "arc", "text"
    data: dict


@dataclass
class LibSymbol:
    lib_id: str  # e.g. "Device:R"
    ref_prefix: str
    is_power: bool = False
    pin_names_offset: float = 1.016
    hide_pin_numbers: bool = False
    hide_pin_names: bool = False
    graphics: List[GraphicPrim] = field(default_factory=list)
    pins: List[PinDef] = field(default_factory=list)
    default_ref_pos: Tuple[float, float] = (0.0, 3.81)
    default_val_pos: Tuple[float, float] = (0.0, -3.81)

    @property
    def short_name(self) -> str:
        return self.lib_id.split(":", 1)[1] if ":" in self.lib_id else self.lib_id


def local_to_sheet(
    lx: float, ly: float, sx: float, sy: float, rot: int
) -> Tuple[float, float]:
    """KiCad symbol-local (+Y up) -> sheet (+Y down) transform."""
    r = rot % 360
    if r == 0:
        rx, ry = lx, ly
    elif r == 90:
        rx, ry = -ly, lx
    elif r == 180:
        rx, ry = -lx, -ly
    elif r == 270:
        rx, ry = ly, -lx
    else:
        rad = math.radians(r)
        rx = lx * math.cos(rad) - ly * math.sin(rad)
        ry = lx * math.sin(rad) + ly * math.cos(rad)
    return (snap(sx + rx), snap(sy - ry))


def pin_dir_vector(angle: int) -> Tuple[float, float]:
    """Unit vector in symbol-local space (+Y up) along pin orientation."""
    a = angle % 360
    if a == 0:
        return (1.0, 0.0)
    if a == 90:
        return (0.0, 1.0)
    if a == 180:
        return (-1.0, 0.0)
    if a == 270:
        return (0.0, -1.0)
    rad = math.radians(a)
    return (math.cos(rad), math.sin(rad))


# ---------------------------------------------------------------------------
# Standard & Custom Library Symbol Definitions
# ---------------------------------------------------------------------------

def build_library() -> Dict[str, LibSymbol]:
    lib: Dict[str, LibSymbol] = {}

    # 1. Resistor (vertical default: pin 1 top (0, 3.81), pin 2 bottom (0, -3.81))
    lib["Device:R"] = LibSymbol(
        lib_id="Device:R",
        ref_prefix="R",
        hide_pin_numbers=True,
        hide_pin_names=True,
        graphics=[
            GraphicPrim("rect", {"x1": -1.016, "y1": -2.54, "x2": 1.016, "y2": 2.54, "fill": "none"}),
        ],
        pins=[
            PinDef("1", "~", 0.0, 3.81, 270, 1.27, "passive", True, True),
            PinDef("2", "~", 0.0, -3.81, 90, 1.27, "passive", True, True),
        ],
    )

    # 2. Unpolarized Capacitor (vertical: pin 1 top (0, 3.81), pin 2 bottom (0, -3.81))
    lib["Device:C"] = LibSymbol(
        lib_id="Device:C",
        ref_prefix="C",
        hide_pin_numbers=True,
        hide_pin_names=True,
        graphics=[
            GraphicPrim("poly", {"pts": [(-2.032, 0.762), (2.032, 0.762)], "width": 0.4064}),
            GraphicPrim("poly", {"pts": [(-2.032, -0.762), (2.032, -0.762)], "width": 0.4064}),
        ],
        pins=[
            PinDef("1", "~", 0.0, 3.81, 270, 3.048, "passive", True, True),
            PinDef("2", "~", 0.0, -3.81, 90, 3.048, "passive", True, True),
        ],
    )

    # 3. Polarized Electrolytic Capacitor (vertical: pin 1 (+) top, pin 2 (-) bottom)
    lib["Device:C_Polarized"] = LibSymbol(
        lib_id="Device:C_Polarized",
        ref_prefix="C",
        hide_pin_numbers=True,
        hide_pin_names=True,
        graphics=[
            GraphicPrim("rect", {"x1": -2.286, "y1": 0.508, "x2": 2.286, "y2": 1.016, "fill": "outline"}),
            GraphicPrim("poly", {"pts": [(-2.286, -0.762), (2.286, -0.762)], "width": 0.45}),
            # Plus sign
            GraphicPrim("poly", {"pts": [(-1.905, 1.905), (-1.143, 1.905)], "width": 0.25}),
            GraphicPrim("poly", {"pts": [(-1.524, 1.524), (-1.524, 2.286)], "width": 0.25}),
        ],
        pins=[
            PinDef("1", "+", 0.0, 3.81, 270, 2.794, "passive", True, True),
            PinDef("2", "-", 0.0, -3.81, 90, 3.048, "passive", True, True),
        ],
    )

    # 4. Fuse (horizontal default: pin 1 left (-3.81, 0), pin 2 right (3.81, 0))
    lib["Device:Fuse"] = LibSymbol(
        lib_id="Device:Fuse",
        ref_prefix="F",
        hide_pin_numbers=True,
        hide_pin_names=True,
        graphics=[
            GraphicPrim("rect", {"x1": -2.54, "y1": -1.016, "x2": 2.54, "y2": 1.016, "fill": "none"}),
            GraphicPrim("poly", {"pts": [(-2.54, 0.0), (2.54, 0.0)], "width": 0.254}),
        ],
        pins=[
            PinDef("1", "~", -3.81, 0.0, 0, 1.27, "passive", True, True),
            PinDef("2", "~", 3.81, 0.0, 180, 1.27, "passive", True, True),
        ],
    )

    # 5. Standard Diode (horizontal: pin 1 Cathode left (-3.81, 0), pin 2 Anode right (3.81, 0))
    # Note: KiCad Device:D has Pin 1 = K (left), Pin 2 = A (right).
    # For left-to-right forward conduction (Anode left -> Cathode right), rotate 180!
    lib["Device:D"] = LibSymbol(
        lib_id="Device:D",
        ref_prefix="D",
        hide_pin_numbers=True,
        hide_pin_names=True,
        graphics=[
            GraphicPrim("poly", {"pts": [(1.27, 1.27), (1.27, -1.27), (-1.27, 0.0), (1.27, 1.27)], "fill": "none"}),
            GraphicPrim("poly", {"pts": [(-1.27, 1.27), (-1.27, -1.27)], "width": 0.35}),
        ],
        pins=[
            PinDef("1", "K", -3.81, 0.0, 0, 2.54, "passive", True, True),
            PinDef("2", "A", 3.81, 0.0, 180, 2.54, "passive", True, True),
        ],
    )

    # 6. Schottky Diode (horizontal: pin 1 K left, pin 2 A right)
    lib["Device:D_Schottky"] = LibSymbol(
        lib_id="Device:D_Schottky",
        ref_prefix="D",
        hide_pin_numbers=True,
        hide_pin_names=True,
        graphics=[
            GraphicPrim("poly", {"pts": [(1.27, 1.27), (1.27, -1.27), (-1.27, 0.0), (1.27, 1.27)], "fill": "none"}),
            GraphicPrim("poly", {
                "pts": [(-0.762, 1.27), (-1.27, 1.27), (-1.27, -1.27), (-1.778, -1.27)],
                "width": 0.30,
            }),
        ],
        pins=[
            PinDef("1", "K", -3.81, 0.0, 0, 2.54, "passive", True, True),
            PinDef("2", "A", 3.81, 0.0, 180, 2.54, "passive", True, True),
        ],
    )

    # 7. Unidirectional TVS / Zener Diode (vertical: pin 1 K top (0, 3.81), pin 2 A bottom (0, -3.81))
    lib["Device:D_TVS"] = LibSymbol(
        lib_id="Device:D_TVS",
        ref_prefix="D",
        hide_pin_numbers=True,
        hide_pin_names=True,
        graphics=[
            GraphicPrim("poly", {"pts": [(-1.27, -1.27), (1.27, -1.27), (0.0, 1.27), (-1.27, -1.27)], "fill": "none"}),
            GraphicPrim("poly", {
                "pts": [(-1.778, 0.762), (-1.27, 1.27), (1.27, 1.27), (1.778, 1.778)],
                "width": 0.30,
            }),
        ],
        pins=[
            PinDef("1", "K", 0.0, 3.81, 270, 2.54, "passive", True, True),
            PinDef("2", "A", 0.0, -3.81, 90, 2.54, "passive", True, True),
        ],
    )

    # 8. LED (vertical: pin 2 A top (0, 3.81), pin 1 K bottom (0, -3.81))
    lib["Device:LED"] = LibSymbol(
        lib_id="Device:LED",
        ref_prefix="D",
        hide_pin_numbers=True,
        hide_pin_names=True,
        graphics=[
            GraphicPrim("poly", {"pts": [(-1.27, 1.27), (1.27, 1.27), (0.0, -1.27), (-1.27, 1.27)], "fill": "none"}),
            GraphicPrim("poly", {"pts": [(-1.27, -1.27), (1.27, -1.27)], "width": 0.35}),
            # Light arrows
            GraphicPrim("poly", {"pts": [(1.524, 0.508), (2.794, -0.508)], "width": 0.2}),
            GraphicPrim("poly", {"pts": [(2.286, -0.508), (2.794, -0.508), (2.667, 0.0)], "width": 0.2}),
            GraphicPrim("poly", {"pts": [(1.524, -0.508), (2.794, -1.524)], "width": 0.2}),
            GraphicPrim("poly", {"pts": [(2.286, -1.524), (2.794, -1.524), (2.667, -1.016)], "width": 0.2}),
        ],
        pins=[
            PinDef("2", "A", 0.0, 3.81, 270, 2.54, "passive", True, True),
            PinDef("1", "K", 0.0, -3.81, 90, 2.54, "passive", True, True),
        ],
    )

    # 9. L7805 Linear Regulator (Pin 1 IN left, Pin 2 GND bottom, Pin 3 OUT right)
    lib["Regulator_Linear:L7805"] = LibSymbol(
        lib_id="Regulator_Linear:L7805",
        ref_prefix="U",
        pin_names_offset=0.762,
        graphics=[
            GraphicPrim("rect", {"x1": -7.62, "y1": -3.81, "x2": 7.62, "y2": 3.81, "fill": "background"}),
        ],
        pins=[
            PinDef("1", "IN", -10.16, 1.27, 0, 2.54, "power_in"),
            PinDef("2", "GND", 0.0, -6.35, 90, 2.54, "power_in"),
            PinDef("3", "OUT", 10.16, 1.27, 180, 2.54, "power_out"),
        ],
    )

    # 10. BSS138 N-MOSFET (SOT-23: Pin 1 Gate left, Pin 3 Drain top, Pin 2 Source bottom)
    lib["Transistor_FET:BSS138"] = LibSymbol(
        lib_id="Transistor_FET:BSS138",
        ref_prefix="Q",
        hide_pin_names=True,
        graphics=[
            GraphicPrim("circle", {"cx": 0.762, "cy": 0.0, "r": 3.556, "fill": "none"}),
            # Gate vertical bar
            GraphicPrim("poly", {"pts": [(-1.016, 2.032), (-1.016, -2.032)], "width": 0.35}),
            # Broken channel bars (enhancement mode)
            GraphicPrim("poly", {"pts": [(-0.254, 2.286), (-0.254, 1.016)], "width": 0.35}),
            GraphicPrim("poly", {"pts": [(-0.254, 0.508), (-0.254, -0.508)], "width": 0.35}),
            GraphicPrim("poly", {"pts": [(-0.254, -1.016), (-0.254, -2.286)], "width": 0.35}),
            # Drain lead inside body
            GraphicPrim("poly", {"pts": [(-0.254, 1.651), (2.54, 1.651), (2.54, 2.54)], "width": 0.254}),
            # Source lead + substrate tie
            GraphicPrim("poly", {"pts": [(-0.254, 0.0), (2.54, 0.0), (2.54, -2.54)], "width": 0.254}),
            GraphicPrim("poly", {"pts": [(-0.254, -1.651), (2.54, -1.651)], "width": 0.254}),
            # N-channel arrow pointing IN toward channel (left)
            GraphicPrim("poly", {"pts": [(-0.127, 0.0), (1.016, 0.508), (1.016, -0.508), (-0.127, 0.0)], "fill": "outline"}),
            # Gate connection to bar
            GraphicPrim("poly", {"pts": [(-2.54, -1.27), (-1.016, -1.27)], "width": 0.254}),
        ],
        pins=[
            PinDef("1", "G", -5.08, -1.27, 0, 2.54, "input", True, False),
            PinDef("3", "D", 2.54, 5.08, 270, 2.54, "passive", True, False),
            PinDef("2", "S", 2.54, -5.08, 90, 2.54, "passive", True, False),
        ],
    )

    # 11. AOD21357 P-Channel Power MOSFET (TO-252: Pin 1 Gate left, Pin 3 Source TOP, Pin 2 Drain BOTTOM)
    lib["Transistor_FET:AOD21357"] = LibSymbol(
        lib_id="Transistor_FET:AOD21357",
        ref_prefix="Q",
        hide_pin_names=True,
        graphics=[
            GraphicPrim("circle", {"cx": 0.762, "cy": 0.0, "r": 3.81, "fill": "background"}),
            # Gate vertical bar
            GraphicPrim("poly", {"pts": [(-1.016, 2.286), (-1.016, -2.286)], "width": 0.40}),
            # Broken channel bars (enhancement mode)
            GraphicPrim("poly", {"pts": [(-0.254, 2.413), (-0.254, 1.143)], "width": 0.40}),
            GraphicPrim("poly", {"pts": [(-0.254, 0.635), (-0.254, -0.635)], "width": 0.40}),
            GraphicPrim("poly", {"pts": [(-0.254, -1.143), (-0.254, -2.413)], "width": 0.40}),
            # Source (TOP) + substrate tie
            GraphicPrim("poly", {"pts": [(-0.254, 1.778), (2.54, 1.778), (2.54, 2.54)], "width": 0.254}),
            GraphicPrim("poly", {"pts": [(-0.254, 0.0), (2.54, 0.0), (2.54, 1.778)], "width": 0.254}),
            # Drain (BOTTOM)
            GraphicPrim("poly", {"pts": [(-0.254, -1.778), (2.54, -1.778), (2.54, -2.54)], "width": 0.254}),
            # P-channel arrow pointing OUT away from channel (right)
            GraphicPrim("poly", {"pts": [(1.143, 0.0), (0.0, 0.508), (0.0, -0.508), (1.143, 0.0)], "fill": "outline"}),
            # Gate stub
            GraphicPrim("poly", {"pts": [(-2.54, 0.0), (-1.016, 0.0)], "width": 0.254}),
        ],
        pins=[
            PinDef("1", "G", -5.08, 0.0, 0, 2.54, "input", True, False),
            PinDef("3", "S", 2.54, 5.08, 270, 2.54, "passive", True, False),
            PinDef("2", "D", 2.54, -5.08, 90, 2.54, "passive", True, False),
        ],
    )

    # 12. MMBT4401 NPN BJT (SOT-23: Pin 1 Base left, Pin 3 Collector TOP, Pin 2 Emitter BOTTOM)
    lib["Transistor_BJT:MMBT4401"] = LibSymbol(
        lib_id="Transistor_BJT:MMBT4401",
        ref_prefix="Q",
        hide_pin_names=True,
        graphics=[
            GraphicPrim("circle", {"cx": 0.508, "cy": 0.0, "r": 3.048, "fill": "none"}),
            GraphicPrim("poly", {"pts": [(-0.762, 1.905), (-0.762, -1.905)], "width": 0.40}),
            GraphicPrim("poly", {"pts": [(-2.54, 0.0), (-0.762, 0.0)], "width": 0.254}),
            # Collector
            GraphicPrim("poly", {"pts": [(-0.762, 0.762), (2.54, 2.54)], "width": 0.254}),
            # Emitter
            GraphicPrim("poly", {"pts": [(-0.762, -0.762), (2.54, -2.54)], "width": 0.254}),
            # NPN arrow pointing OUT on emitter (down-right)
            GraphicPrim("poly", {"pts": [(1.905, -2.195), (0.85, -2.15), (1.30, -1.35), (1.905, -2.195)], "fill": "outline"}),
        ],
        pins=[
            PinDef("1", "B", -5.08, 0.0, 0, 2.54, "input", True, False),
            PinDef("3", "C", 2.54, 5.08, 270, 2.54, "passive", True, False),
            PinDef("2", "E", 2.54, -5.08, 90, 2.54, "passive", True, False),
        ],
    )

    # 13. MMBT4403 PNP BJT (SOT-23: Pin 1 Base left, Pin 2 Emitter TOP, Pin 3 Collector BOTTOM)
    # Note: Placed with Emitter at TOP so it mates directly with MMBT4401 Emitter in totem-pole!
    lib["Transistor_BJT:MMBT4403"] = LibSymbol(
        lib_id="Transistor_BJT:MMBT4403",
        ref_prefix="Q",
        hide_pin_names=True,
        graphics=[
            GraphicPrim("circle", {"cx": 0.508, "cy": 0.0, "r": 3.048, "fill": "none"}),
            GraphicPrim("poly", {"pts": [(-0.762, 1.905), (-0.762, -1.905)], "width": 0.40}),
            GraphicPrim("poly", {"pts": [(-2.54, 0.0), (-0.762, 0.0)], "width": 0.254}),
            # Emitter (TOP)
            GraphicPrim("poly", {"pts": [(-0.762, 0.762), (2.54, 2.54)], "width": 0.254}),
            # Collector (BOTTOM)
            GraphicPrim("poly", {"pts": [(-0.762, -0.762), (2.54, -2.54)], "width": 0.254}),
            # PNP arrow pointing IN on emitter (down-left toward base)
            GraphicPrim("poly", {"pts": [(0.0, 1.17), (1.05, 1.22), (0.60, 2.02), (0.0, 1.17)], "fill": "outline"}),
        ],
        pins=[
            PinDef("1", "B", -5.08, 0.0, 0, 2.54, "input", True, False),
            PinDef("2", "E", 2.54, 5.08, 270, 2.54, "passive", True, False),
            PinDef("3", "C", 2.54, -5.08, 90, 2.54, "passive", True, False),
        ],
    )

    # 14. 2-Pin Connector / Terminal Block (pins on RIGHT: Pin 1 top (5.08, 2.54), Pin 2 bottom (5.08, -2.54))
    lib["Connector:Conn_01x02"] = LibSymbol(
        lib_id="Connector:Conn_01x02",
        ref_prefix="J",
        pin_names_offset=0.762,
        graphics=[
            GraphicPrim("rect", {"x1": -2.54, "y1": -5.08, "x2": 2.54, "y2": 5.08, "fill": "background"}),
            GraphicPrim("circle", {"cx": 0.0, "cy": 2.54, "r": 0.889, "fill": "none"}),
            GraphicPrim("circle", {"cx": 0.0, "cy": -2.54, "r": 0.889, "fill": "none"}),
        ],
        pins=[
            PinDef("1", "1", 5.08, 2.54, 180, 2.54, "passive", True, False),
            PinDef("2", "2", 5.08, -2.54, 180, 2.54, "passive", True, False),
        ],
    )

    # 15. 2-Pin Output Terminal Block (pins on LEFT: Pin 1 top (-5.08, 2.54), Pin 2 bottom (-5.08, -2.54))
    lib["Connector:Screw_Terminal_01x02"] = LibSymbol(
        lib_id="Connector:Screw_Terminal_01x02",
        ref_prefix="J",
        pin_names_offset=0.762,
        graphics=[
            GraphicPrim("rect", {"x1": -2.54, "y1": -5.08, "x2": 2.54, "y2": 5.08, "fill": "background"}),
            GraphicPrim("circle", {"cx": 0.0, "cy": 2.54, "r": 0.889, "fill": "none"}),
            GraphicPrim("circle", {"cx": 0.0, "cy": -2.54, "r": 0.889, "fill": "none"}),
        ],
        pins=[
            PinDef("1", "+", -5.08, 2.54, 0, 2.54, "passive", True, False),
            PinDef("2", "-", -5.08, -2.54, 0, 2.54, "passive", True, False),
        ],
    )

    # 16. Rotary Encoder with Push-Button Switch (EC11E / PEC11R)
    # Pins on RIGHT (outputs to filters) and BOTTOM (commons to GND):
    #   A  -> (7.62, +10.16)   (pin "A")
    #   B  -> (7.62,  +2.54)   (pin "B")
    #   S1 -> (7.62,  -7.62)   (pin "S1")
    #   C  -> (-2.54, -15.24)  (pin "C")  -> GND
    #   S2 -> (2.54,  -15.24)  (pin "S2") -> GND
    lib["Device:RotaryEncoder_Switch"] = LibSymbol(
        lib_id="Device:RotaryEncoder_Switch",
        ref_prefix="SW",
        pin_names_offset=0.762,
        graphics=[
            GraphicPrim("rect", {"x1": -5.08, "y1": -12.70, "x2": 5.08, "y2": 12.70, "fill": "background"}),
            # Rotary dial graphic
            GraphicPrim("circle", {"cx": -1.27, "cy": 6.35, "r": 2.54, "fill": "none"}),
            GraphicPrim("poly", {"pts": [(-1.27, 6.35), (0.508, 8.128)], "width": 0.30}),
            # Divider line between encoder & switch
            GraphicPrim("poly", {"pts": [(-5.08, -2.54), (5.08, -2.54)], "width": 0.15, "stroke_dash": True}),
            # Push-button symbol inside lower half
            GraphicPrim("circle", {"cx": -3.175, "cy": -7.62, "r": 0.45, "fill": "none"}),
            GraphicPrim("circle", {"cx": -0.254, "cy": -7.62, "r": 0.45, "fill": "none"}),
            GraphicPrim("poly", {"pts": [(-3.175, -5.842), (-0.254, -5.842)], "width": 0.25}),
            GraphicPrim("poly", {"pts": [(-1.7145, -5.842), (-1.7145, -4.318)], "width": 0.25}),
        ],
        pins=[
            PinDef("A", "A", 7.62, 10.16, 180, 2.54, "passive"),
            PinDef("B", "B", 7.62, 2.54, 180, 2.54, "passive"),
            PinDef("S1", "S1", 7.62, -7.62, 180, 2.54, "passive"),
            PinDef("C", "C", -2.54, -15.24, 90, 2.54, "passive"),
            PinDef("S2", "S2", 2.54, -15.24, 90, 2.54, "passive"),
        ],
    )

    # 17. Waveshare RP2040-Zero (23 castellated edge pins, exact verified pinout!)
    # Organized functionally for clean schematic readability with exact physical pin numbers:
    # Left side (11 pins, y from +30.48 down to -30.48):
    #   Pin 1:  5V       (+30.48)
    #   Pin 3:  3V3      (+25.40)
    #   Pin 2:  GND      (+20.32)
    #   (gap)
    #   Pin 7:  GP26/PWM5A (+10.16)
    #   Pin 6:  GP27/PWM5B (+5.08)
    #   Pin 5:  GP28/PWM6A (0.00)
    #   (gap)
    #   Pin 11: GP12       (-10.16)
    #   Pin 10: GP13       (-15.24)
    #   Pin 9:  GP14       (-20.32)
    #   Pin 8:  GP15       (-25.40)
    #   Pin 4:  GP29/ADC3  (-30.48)
    # Right side (12 pins, grouped in 3 clusters of 4: CH1, CH2, CH3):
    #   Pin 23: GP0        (+30.48)
    #   Pin 22: GP1        (+25.40)
    #   Pin 21: GP2        (+20.32)
    #   Pin 20: GP3        (+15.24)
    #   Pin 19: GP4        (+5.08)
    #   Pin 18: GP5        (0.00)
    #   Pin 17: GP6        (-5.08)
    #   Pin 16: GP7        (-10.16)
    #   Pin 15: GP8        (-20.32)
    #   Pin 14: GP9        (-25.40)
    #   Pin 13: GP10       (-30.48)
    #   Pin 12: GP11       (-35.56)
    lib["MCU_Module:Waveshare_RP2040-Zero"] = LibSymbol(
        lib_id="MCU_Module:Waveshare_RP2040-Zero",
        ref_prefix="U",
        pin_names_offset=1.016,
        graphics=[
            GraphicPrim("rect", {"x1": -20.32, "y1": -40.64, "x2": 20.32, "y2": 35.56, "fill": "background"}),
            GraphicPrim("text", {"x": 0.0, "y": 32.5, "text": "USB-C (onboard)", "size": 1.4}),
            GraphicPrim("text", {"x": 0.0, "y": -38.0, "text": "GP16: WS2812 RGB (internal)", "size": 1.25}),
        ],
        pins=[
            # Left side - Power
            PinDef("1", "5V", -25.40, 30.48, 0, 5.08, "power_in"),
            PinDef("3", "3V3", -25.40, 25.40, 0, 5.08, "power_out"),
            PinDef("2", "GND", -25.40, 20.32, 0, 5.08, "power_in"),
            # Left side - PWM Outputs (GP26=PWM5A, GP27=PWM5B, GP28=PWM6A)
            PinDef("7", "GP26/PWM5A", -25.40, 10.16, 0, 5.08, "bidirectional"),
            PinDef("6", "GP27/PWM5B", -25.40, 5.08, 0, 5.08, "bidirectional"),
            PinDef("5", "GP28/PWM6A", -25.40, 0.00, 0, 5.08, "bidirectional"),
            # Left side - Spare GPIOs / ADC3
            PinDef("11", "GP12", -25.40, -10.16, 0, 5.08, "bidirectional"),
            PinDef("10", "GP13", -25.40, -15.24, 0, 5.08, "bidirectional"),
            PinDef("9", "GP14", -25.40, -20.32, 0, 5.08, "bidirectional"),
            PinDef("8", "GP15", -25.40, -25.40, 0, 5.08, "bidirectional"),
            PinDef("4", "GP29/ADC3", -25.40, -30.48, 0, 5.08, "bidirectional"),
            # Right side - CH1 Controls (GP0..GP3)
            PinDef("23", "GP0", 25.40, 30.48, 180, 5.08, "bidirectional"),
            PinDef("22", "GP1", 25.40, 25.40, 180, 5.08, "bidirectional"),
            PinDef("21", "GP2", 25.40, 20.32, 180, 5.08, "bidirectional"),
            PinDef("20", "GP3", 25.40, 15.24, 180, 5.08, "bidirectional"),
            # Right side - CH2 Controls (GP4..GP7)
            PinDef("19", "GP4", 25.40, 5.08, 180, 5.08, "bidirectional"),
            PinDef("18", "GP5", 25.40, 0.00, 180, 5.08, "bidirectional"),
            PinDef("17", "GP6", 25.40, -5.08, 180, 5.08, "bidirectional"),
            PinDef("16", "GP7", 25.40, -10.16, 180, 5.08, "bidirectional"),
            # Right side - CH3 Controls (GP8..GP11)
            PinDef("15", "GP8", 25.40, -20.32, 180, 5.08, "bidirectional"),
            PinDef("14", "GP9", 25.40, -25.40, 180, 5.08, "bidirectional"),
            PinDef("13", "GP10", 25.40, -30.48, 180, 5.08, "bidirectional"),
            PinDef("12", "GP11", 25.40, -35.56, 180, 5.08, "bidirectional"),
        ],
    )

    # 18. Power Symbols (pin at (0, 0))
    def make_supply_power(name: str) -> LibSymbol:
        return LibSymbol(
            lib_id=f"power:{name}",
            ref_prefix="#PWR",
            is_power=True,
            hide_pin_numbers=True,
            hide_pin_names=True,
            graphics=[
                GraphicPrim("poly", {"pts": [(0.0, 0.0), (0.0, 2.54)], "width": 0.254}),
                GraphicPrim("poly", {"pts": [(-1.27, 1.524), (0.0, 2.54), (1.27, 1.524)], "width": 0.254}),
            ],
            pins=[PinDef("1", name, 0.0, 0.0, 90, 0.0, "power_in", True, True)],
        )

    for rail in ("+12V", "+5V_REG", "+5V_MCU", "+3V3"):
        lib[f"power:{rail}"] = make_supply_power(rail)

    lib["power:GND"] = LibSymbol(
        lib_id="power:GND",
        ref_prefix="#PWR",
        is_power=True,
        hide_pin_numbers=True,
        hide_pin_names=True,
        graphics=[
            GraphicPrim("poly", {"pts": [(0.0, 0.0), (0.0, -1.778)], "width": 0.254}),
            GraphicPrim("poly", {"pts": [(-1.778, -1.778), (1.778, -1.778)], "width": 0.30}),
            GraphicPrim("poly", {"pts": [(-1.143, -2.54), (1.143, -2.54)], "width": 0.254}),
            GraphicPrim("poly", {"pts": [(-0.508, -3.302), (0.508, -3.302)], "width": 0.254}),
        ],
        pins=[PinDef("1", "GND", 0.0, 0.0, 270, 0.0, "power_in", True, True)],
    )

    lib["power:PWR_FLAG"] = LibSymbol(
        lib_id="power:PWR_FLAG",
        ref_prefix="#FLG",
        is_power=True,
        hide_pin_numbers=True,
        hide_pin_names=True,
        graphics=[
            GraphicPrim("poly", {"pts": [(0.0, 0.0), (0.0, 1.27), (-0.889, 2.159), (0.0, 3.048), (0.889, 2.159), (0.0, 1.27)], "width": 0.20}),
        ],
        pins=[PinDef("1", "pwr", 0.0, 0.0, 90, 0.0, "power_out", True, True)],
    )

    return lib


# ---------------------------------------------------------------------------
# Schematic Instance Model
# ---------------------------------------------------------------------------

@dataclass
class SymbolInst:
    ref: str
    value: str
    lib_id: str
    x: float
    y: float
    rot: int = 0
    footprint: str = ""
    datasheet: str = "~"
    ref_offset: Tuple[float, float] = (2.54, -2.0)
    val_offset: Tuple[float, float] = (2.54, 1.2)
    ref_justify: str = "left"
    val_justify: str = "left"
    hide_ref: bool = False
    hide_val: bool = False
    mpn: str = ""
    description: str = ""


@dataclass
class Wire:
    x1: float
    y1: float
    x2: float
    y2: float


@dataclass
class Junction:
    x: float
    y: float


@dataclass
class Label:
    name: str
    x: float
    y: float
    angle: int = 0  # 0=text extends right, 180=text extends left
    is_global: bool = False


@dataclass
class NoConnect:
    x: float
    y: float


@dataclass
class BoxFrame:
    x1: float
    y1: float
    x2: float
    y2: float
    title: str
    fill: str = "#f8fafc"
    stroke: str = "#64748b"


@dataclass
class TextNote:
    x: float
    y: float
    text: str
    size: float = 1.6
    bold: bool = False
    color: str = "#1e293b"


class Schematic:
    def __init__(self, project_name: str = "light-controller"):
        self.project_name = project_name
        self.root_uuid = det_uuid("root-schematic")
        self.lib = build_library()
        self.symbols: List[SymbolInst] = []
        self.wires: List[Wire] = []
        self.junctions: List[Junction] = []
        self.labels: List[Label] = []
        self.no_connects: List[NoConnect] = []
        self.boxes: List[BoxFrame] = []
        self.notes: List[TextNote] = []
        self._pwr_idx = 0
        self._flg_idx = 0
        self._sym_map: Dict[str, SymbolInst] = {}

    def add_sym(self, inst: SymbolInst) -> SymbolInst:
        assert inst.lib_id in self.lib, f"Unknown lib_id {inst.lib_id}"
        assert inst.ref not in self._sym_map, f"Duplicate ref {inst.ref}"
        self.symbols.append(inst)
        self._sym_map[inst.ref] = inst
        return inst

    def add_power(self, rail: str, x: float, y: float, rot: int = 0, label_dy: Optional[float] = None) -> SymbolInst:
        self._pwr_idx += 1
        ref = f"#PWR{self._pwr_idx:03d}"
        if rail == "GND":
            vo = (0.0, 4.8) if label_dy is None else (0.0, label_dy)
        else:
            vo = (0.0, -4.0) if label_dy is None else (0.0, label_dy)
        inst = SymbolInst(
            ref=ref,
            value=rail,
            lib_id=f"power:{rail}",
            x=snap(x),
            y=snap(y),
            rot=rot,
            ref_offset=(0.0, 0.0),
            val_offset=vo,
            ref_justify="center",
            val_justify="center",
            hide_ref=True,
            hide_val=(rail == "GND"),  # GND symbol is universally recognized; hide text on SVG clutter? Show subtle GND in KiCad
        )
        # Keep GND value visible in KiCad? Actually hiding GND text makes schematics cleaner, or keep visible!
        inst.hide_val = (rail == "GND")
        return self.add_sym(inst)

    def add_pwr_flag(self, x: float, y: float) -> SymbolInst:
        self._flg_idx += 1
        ref = f"#FLG{self._flg_idx:02d}"
        return self.add_sym(
            SymbolInst(
                ref=ref,
                value="PWR_FLAG",
                lib_id="power:PWR_FLAG",
                x=snap(x),
                y=snap(y),
                rot=0,
                ref_offset=(0.0, 0.0),
                val_offset=(0.0, -4.2),
                ref_justify="center",
                val_justify="center",
                hide_ref=True,
                hide_val=False,
            )
        )

    def pin_pos(self, ref: str, pin_num: str) -> Tuple[float, float]:
        inst = self._sym_map[ref]
        ls = self.lib[inst.lib_id]
        for p in ls.pins:
            if p.number == pin_num:
                return local_to_sheet(p.x, p.y, inst.x, inst.y, inst.rot)
        raise KeyError(f"Pin {pin_num} not found on {ref} ({inst.lib_id})")

    def wire(self, x1: float, y1: float, x2: float, y2: float) -> None:
        x1, y1, x2, y2 = snap(x1), snap(y1), snap(x2), snap(y2)
        if (x1, y1) != (x2, y2):
            self.wires.append(Wire(x1, y1, x2, y2))

    def wire_pts(self, pts: List[Tuple[float, float]]) -> None:
        for a, b in zip(pts, pts[1:]):
            self.wire(a[0], a[1], b[0], b[1])

    def junc(self, x: float, y: float) -> None:
        pt = (snap(x), snap(y))
        for j in self.junctions:
            if (j.x, j.y) == pt:
                return
        self.junctions.append(Junction(pt[0], pt[1]))

    def label(self, name: str, x: float, y: float, angle: int = 0) -> None:
        self.labels.append(Label(name, snap(x), snap(y), angle, False))

    def nc(self, x: float, y: float) -> None:
        self.no_connects.append(NoConnect(snap(x), snap(y)))


# ---------------------------------------------------------------------------
# Circuit Construction (Exact Layout on A2: 594mm x 420mm, 2.54mm Grid)
# ---------------------------------------------------------------------------

def build_light_controller_schematic() -> Schematic:
    sch = Schematic("light-controller")

    # =======================================================================
    # ZONE FRAMES
    # =======================================================================
    sch.boxes.append(BoxFrame(16, 16, 212, 152, "1. POWER SUPPLY (12V DC INPUT & L7805 5V REGULATOR)", "#f8fafc", "#475569"))
    sch.boxes.append(BoxFrame(16, 160, 212, 404, "2. MICROCONTROLLER (WAVESHARE RP2040-ZERO)", "#f8fafc", "#475569"))
    sch.boxes.append(BoxFrame(220, 16, 384, 404, "3. USER CONTROLS (3x ROTARY ENCODER + PUSH SWITCH + EXT ON/OFF SWITCH)", "#f8fafc", "#475569"))
    sch.boxes.append(BoxFrame(392, 16, 578, 354, "4. HIGH-SIDE PWM MOSFET DRIVERS (3x AOD21357 P-CHANNEL, 12V)", "#f8fafc", "#475569"))

    # =======================================================================
    # SECTION 1: POWER SUPPLY (x = 16..212, y = 16..152)
    # =======================================================================
    y_12v = 45.72   # Main +12V bus rail
    y_gnd = 116.84  # Power section GND rail

    # J1: 12V DC Input Screw Terminal
    sch.add_sym(SymbolInst(
        ref="J1", value="12V_IN", lib_id="Connector:Conn_01x02",
        x=30.48, y=48.26, rot=0,
        footprint="TerminalBlock_Phoenix:TerminalBlock_Phoenix_MKDS-1,5-2-5.08_1x02_P5.08mm_Horizontal",
        ref_offset=(-4.0, -7.2), val_offset=(-4.0, 8.0),
        ref_justify="left", val_justify="left",
        mpn="1729128", description="2-Pos 5.08mm Screw Terminal Block (15A)",
    ))
    j1_p1 = sch.pin_pos("J1", "1")  # (35.56, 45.72)
    j1_p2 = sch.pin_pos("J1", "2")  # (35.56, 50.80)

    # F1: 15A Main Fuse
    sch.add_sym(SymbolInst(
        ref="F1", value="15A", lib_id="Device:Fuse",
        x=48.26, y=y_12v, rot=0,
        footprint="Fuse:Fuseholder_Blade_ATO_Littelfuse_Pudenz_2_Pin",
        ref_offset=(0.0, -4.2), val_offset=(0.0, 3.8),
        ref_justify="center", val_justify="center",
        mpn="0287015.PXCN", description="15A Automotive ATO Blade Fuse + Holder",
    ))
    sch.wire(j1_p1[0], j1_p1[1], *sch.pin_pos("F1", "1"))
    sch.wire_pts([j1_p2, (38.10, j1_p2[1]), (38.10, y_gnd), (195.58, y_gnd)])

    # Bus protection & bulk decoupling at spaced X positions (zero label overlap)
    x_tvs = 58.42
    x_c1 = 71.12
    x_c2 = 86.36
    x_12tap = 93.98

    sch.add_sym(SymbolInst(
        ref="D1", value="SMBJ15A", lib_id="Device:D_TVS",
        x=x_tvs, y=68.58, rot=0,
        footprint="Diode_SMD:D_SMB",
        ref_offset=(-2.5, -1.6), val_offset=(-2.5, 1.8),
        ref_justify="right", val_justify="right",
        mpn="SMBJ15A", description="15V 600W Unidirectional TVS Diode (SMB)",
    ))
    sch.add_sym(SymbolInst(
        ref="C1", value="470uF/25V", lib_id="Device:C_Polarized",
        x=x_c1, y=68.58, rot=0,
        footprint="Capacitor_THT:CP_Radial_D10.0mm_P5.00mm",
        ref_offset=(2.8, -1.6), val_offset=(2.8, 1.8),
        mpn="EEU-FR1E471", description="470uF 25V Low-ESR Electrolytic Capacitor",
    ))
    sch.add_sym(SymbolInst(
        ref="C2", value="100nF/50V", lib_id="Device:C",
        x=x_c2, y=86.36, rot=0,
        footprint="Capacitor_SMD:C_0805_2012Metric",
        ref_offset=(2.6, -1.6), val_offset=(2.6, 1.8),
        mpn="CL21B104KBCNNNC", description="100nF 50V X7R Ceramic Capacitor (0805)",
    ))

    # Connect +12V bus after F1
    f1_p2 = sch.pin_pos("F1", "2")
    sch.wire(f1_p2[0], y_12v, x_12tap, y_12v)
    for ref, x in [("D1", x_tvs), ("C1", x_c1), ("C2", x_c2)]:
        sch.wire(x, y_12v, *sch.pin_pos(ref, "1"))
        sch.junc(x, y_12v)
        sch.wire(*sch.pin_pos(ref, "2"), x, y_gnd)
        sch.junc(x, y_gnd)

    # +12V power symbol & PWR_FLAG well separated
    sch.wire(x_12tap, y_12v, x_12tap, 33.02)
    sch.junc(x_12tap, y_12v)
    sch.add_power("+12V", x_12tap, 33.02)
    sch.wire(x_12tap, 33.02, x_12tap - 12.70, 33.02)
    sch.junc(x_12tap, 33.02)
    sch.add_pwr_flag(x_12tap - 12.70, 33.02)

    # Reverse-polarity series diode D2 (1N4007) feeding L7805
    # Device:D rotated 180 -> Pin 2 (A) on LEFT (-3.81), Pin 1 (K) on RIGHT (+3.81)
    sch.add_sym(SymbolInst(
        ref="D2", value="1N4007", lib_id="Device:D",
        x=104.14, y=y_12v, rot=180,
        footprint="Diode_THT:D_DO-41_SOD81_P10.16mm_Horizontal",
        ref_offset=(0.0, -4.2), val_offset=(0.0, 3.8),
        ref_justify="center", val_justify="center",
        mpn="1N4007", description="1A 1000V Rectifier Diode (Reverse-Polarity Protection)",
    ))
    sch.wire(x_12tap, y_12v, *sch.pin_pos("D2", "2"))

    # C3 (330nF) at L7805 input
    x_c3 = 114.30
    sch.add_sym(SymbolInst(
        ref="C3", value="330nF/50V", lib_id="Device:C",
        x=x_c3, y=68.58, rot=0,
        footprint="Capacitor_SMD:C_0805_2012Metric",
        ref_offset=(-2.8, -1.6), val_offset=(-2.8, 1.8),
        ref_justify="right", val_justify="right",
        mpn="CL21B334KBFNNNE", description="330nF 50V X7R Capacitor (7805 Input Stability)",
    ))

    # U2: L7805CV (Pin 1 IN at (-10.16, +1.27), Pin 2 GND at (0, -6.35), Pin 3 OUT at (+10.16, +1.27))
    # Place U2 at y = 46.99 so IN/OUT align EXACTLY with y_12v = 45.72!
    u2_x, u2_y = 132.08, 46.99
    sch.add_sym(SymbolInst(
        ref="U2", value="L7805CV", lib_id="Regulator_Linear:L7805",
        x=u2_x, y=u2_y, rot=0,
        footprint="Package_TO_SOT_THT:TO-220-3_Vertical",
        ref_offset=(0.0, -8.5), val_offset=(0.0, -5.8),
        ref_justify="center", val_justify="center",
        mpn="L7805CV", description="5V 1.5A Linear Voltage Regulator (TO-220)",
    ))
    u2_in = sch.pin_pos("U2", "1")    # (121.92, 45.72)
    u2_gnd = sch.pin_pos("U2", "2")   # (132.08, 53.34)
    u2_out = sch.pin_pos("U2", "3")   # (142.24, 45.72)

    sch.wire(*sch.pin_pos("D2", "1"), *u2_in)
    sch.wire(x_c3, y_12v, *sch.pin_pos("C3", "1"))
    sch.junc(x_c3, y_12v)
    sch.wire(*sch.pin_pos("C3", "2"), x_c3, y_gnd)
    sch.junc(x_c3, y_gnd)
    sch.wire(*u2_gnd, u2_x, y_gnd)
    sch.junc(u2_x, y_gnd)

    # D3: 1N4007 across L7805 (Anode at OUT, Cathode at IN) at y = 30.48
    # rot=0 has Pin 1 (K) on LEFT, Pin 2 (A) on RIGHT -> perfect!
    y_d3 = 30.48
    sch.add_sym(SymbolInst(
        ref="D3", value="1N4007", lib_id="Device:D",
        x=u2_x, y=y_d3, rot=0,
        footprint="Diode_THT:D_DO-41_SOD81_P10.16mm_Horizontal",
        ref_offset=(0.0, -4.2), val_offset=(0.0, 3.6),
        ref_justify="center", val_justify="center",
        mpn="1N4007", description="1A 1000V Reverse-Discharge Protection Diode across 7805",
    ))
    sch.wire_pts([(119.38, y_12v), (119.38, y_d3), sch.pin_pos("D3", "1")])
    sch.junc(119.38, y_12v)
    sch.wire_pts([(147.32, y_12v), (147.32, y_d3), sch.pin_pos("D3", "2")])
    sch.junc(147.32, y_12v)

    # 7805 Output caps C4 (100nF), C5 (10uF), +5V_REG rail, D5 PWR LED + R1
    x_c4 = 152.40
    x_c5 = 162.56
    x_led = 177.80
    sch.add_sym(SymbolInst(
        ref="C4", value="100nF/25V", lib_id="Device:C",
        x=x_c4, y=68.58, rot=0,
        footprint="Capacitor_SMD:C_0805_2012Metric",
        ref_offset=(-2.6, -1.6), val_offset=(-2.6, 1.8),
        ref_justify="right", val_justify="right",
        mpn="CL21B104KBCNNNC", description="100nF 25V Ceramic Capacitor (7805 Output)",
    ))
    sch.add_sym(SymbolInst(
        ref="C5", value="10uF/16V", lib_id="Device:C_Polarized",
        x=x_c5, y=68.58, rot=0,
        footprint="Capacitor_THT:CP_Radial_D5.0mm_P2.00mm",
        ref_offset=(2.8, -1.6), val_offset=(2.8, 1.8),
        mpn="UVR1C100MDD", description="10uF 16V Electrolytic Capacitor (7805 Output)",
    ))
    sch.add_sym(SymbolInst(
        ref="R1", value="1k", lib_id="Device:R",
        x=x_led, y=60.96, rot=0,
        footprint="Resistor_SMD:R_0805_2012Metric",
        ref_offset=(2.2, -1.2), val_offset=(2.2, 1.6),
        mpn="RC0805FR-071KL", description="1k 1% 0805 Resistor (Power LED Current Limit)",
    ))
    sch.add_sym(SymbolInst(
        ref="D5", value="LED_GRN", lib_id="Device:LED",
        x=x_led, y=78.74, rot=0,
        footprint="LED_SMD:LED_0805_2012Metric",
        ref_offset=(3.2, -1.2), val_offset=(3.2, 1.6),
        mpn="LTST-C170GKT", description="Green 0805 Power-Good Indicator LED",
    ))

    # D4: SS14 Schottky backfeed blocker (+5V_REG -> +5V_MCU)
    # rot=180 -> Pin 2 (A) LEFT, Pin 1 (K) RIGHT
    sch.add_sym(SymbolInst(
        ref="D4", value="SS14", lib_id="Device:D_Schottky",
        x=185.42, y=y_12v, rot=180,
        footprint="Diode_SMD:D_SMA",
        ref_offset=(0.0, -4.2), val_offset=(0.0, 3.8),
        ref_justify="center", val_justify="center",
        mpn="SS14", description="1A 40V Schottky Diode (USB-C Backfeed Blocker)",
    ))

    sch.wire(*u2_out, *sch.pin_pos("D4", "2"))
    for ref, x in [("C4", x_c4), ("C5", x_c5)]:
        sch.wire(x, y_12v, *sch.pin_pos(ref, "1"))
        sch.junc(x, y_12v)
        sch.wire(*sch.pin_pos(ref, "2"), x, y_gnd)
        sch.junc(x, y_gnd)

    sch.wire(x_led, y_12v, *sch.pin_pos("R1", "1"))
    sch.junc(x_led, y_12v)
    sch.wire(*sch.pin_pos("R1", "2"), *sch.pin_pos("D5", "2"))
    sch.wire(*sch.pin_pos("D5", "1"), x_led, y_gnd)
    sch.junc(x_led, y_gnd)

    # +5V_REG symbol
    sch.wire(x_c5, y_12v, x_c5, 35.56)
    sch.add_power("+5V_REG", x_c5, 35.56)

    # +5V_MCU output after D4 + PWR_FLAG
    d4_k = sch.pin_pos("D4", "1")  # (189.23, 45.72)
    x_5vmcu = 195.58
    sch.wire(d4_k[0], y_12v, x_5vmcu, y_12v)
    sch.wire(x_5vmcu, y_12v, x_5vmcu, 35.56)
    sch.add_power("+5V_MCU", x_5vmcu, 35.56)
    sch.wire(x_5vmcu, y_12v, x_5vmcu, 55.88)
    sch.junc(x_5vmcu, y_12v)
    sch.wire(x_5vmcu, 55.88, x_5vmcu + 7.62, 55.88)
    sch.add_pwr_flag(x_5vmcu + 7.62, 55.88)

    # GND symbol & PWR_FLAG on power rail (PWR_FLAG sits cleanly above GND rail on right)
    sch.add_power("GND", 93.98, y_gnd)
    sch.junc(93.98, y_gnd)
    sch.wire(195.58, y_gnd, 195.58, y_gnd - 5.08)
    sch.add_pwr_flag(195.58, y_gnd - 5.08)

    # Power notes
    sch.notes.append(TextNote(24, 132, "POWER NOTES:", 1.8, True, "#0f172a"))
    sch.notes.append(TextNote(24, 137, "- D4 (SS14) prevents USB-C VBUS from backfeeding U2 (RP2040-Zero ties VBUS directly to 5V pin).", 1.45, False, "#334155"))
    sch.notes.append(TextNote(24, 141.5, "- U2 dissipates ~0.35W @ 50mA (no heatsink needed in TO-220); F1 sized to total 3-ch lamp load (max 15A).", 1.45, False, "#334155"))
    sch.notes.append(TextNote(24, 146, "- +5V_MCU (~4.65V after D4) safely feeds RP2040-Zero onboard 3.3V LDO (>1.1V headroom).", 1.45, False, "#334155"))

    # =======================================================================
    # SECTION 2: MICROCONTROLLER — WAVESHARE RP2040-ZERO (x = 16..212, y = 160..404)
    # =======================================================================
    u1_x, u1_y = 114.30, 241.30
    sch.add_sym(SymbolInst(
        ref="U1", value="RP2040-Zero", lib_id="MCU_Module:Waveshare_RP2040-Zero",
        x=u1_x, y=u1_y, rot=0,
        footprint="Module:Waveshare_RP2040-Zero",
        ref_offset=(-19.5, -38.5), val_offset=(19.5, -38.5),
        ref_justify="left", val_justify="right",
        mpn="RP2040-Zero", description="Waveshare RP2040-Zero Dual-Core ARM Cortex-M0+ Module",
    ))

    # U1 Power Pins
    p_5v = sch.pin_pos("U1", "1")     # (88.90, 210.82)
    p_3v3 = sch.pin_pos("U1", "3")    # (88.90, 215.90)
    p_gnd = sch.pin_pos("U1", "2")    # (88.90, 220.98)

    # 5V_MCU into Pin 1 (routes up above U1)
    sch.wire_pts([p_5v, (76.20, p_5v[1]), (76.20, 193.04)])
    sch.add_power("+5V_MCU", 76.20, 193.04)

    # +3V3 out of Pin 3 + local C6 decoupling (all kept at y <= 220.98, well above PWM_CH1..3!)
    sch.wire_pts([p_3v3, (58.42, p_3v3[1]), (58.42, 193.04)])
    sch.add_power("+3V3", 58.42, 193.04)
    sch.add_sym(SymbolInst(
        ref="C6", value="100nF/16V", lib_id="Device:C",
        x=43.18, y=210.82, rot=0,
        footprint="Capacitor_SMD:C_0805_2012Metric",
        ref_offset=(-2.6, -1.2), val_offset=(-2.6, 1.8),
        ref_justify="right", val_justify="right",
        mpn="CL21B104KBCNNNC", description="100nF 16V +3V3 Local Decoupling Capacitor",
    ))
    sch.wire_pts([(58.42, 200.66), (43.18, 200.66), sch.pin_pos("C6", "1")])
    sch.junc(58.42, 200.66)

    # Pin 2 -> GND horizontal rail at y = 220.98 (completely above PWM_CH1 at y = 231.14)
    sch.wire(p_gnd[0], p_gnd[1], 43.18, p_gnd[1])
    sch.wire(*sch.pin_pos("C6", "2"), 43.18, p_gnd[1])
    sch.junc(43.18, p_gnd[1])
    sch.wire(43.18, p_gnd[1], 35.56, p_gnd[1])
    sch.add_power("GND", 35.56, p_gnd[1])

    # PWM Output Net Labels (Left side of U1: GP26=Pin 7, GP27=Pin 6, GP28=Pin 5)
    for pin_num, net in [("7", "PWM_CH1"), ("6", "PWM_CH2"), ("5", "PWM_CH3")]:
        px, py = sch.pin_pos("U1", pin_num)
        sch.wire(px, py, px - 17.78, py)
        sch.label(net, px - 17.78, py, angle=180)

    # Spare Pins marked with KiCad No-Connect flags (GP12-15, GP29)
    for pin_num in ("11", "10", "9", "8", "4"):
        px, py = sch.pin_pos("U1", pin_num)
        sch.nc(px, py)
    sch.notes.append(TextNote(38, 257, "SPARE GPIOs", 1.5, True, "#64748b"))
    sch.notes.append(TextNote(38, 261.5, "(GP12-15, GP29", 1.35, False, "#64748b"))
    sch.notes.append(TextNote(38, 265.5, "unconnected)", 1.35, False, "#64748b"))

    # Right Side Input Net Labels (CH1: GP0..3, CH2: GP4..7, CH3: GP8..11)
    input_pins = [
        ("23", "ENC1_A"), ("22", "ENC1_B"), ("21", "ENC1_SW"), ("20", "SW1_IN"),
        ("19", "ENC2_A"), ("18", "ENC2_B"), ("17", "ENC2_SW"), ("16", "SW2_IN"),
        ("15", "ENC3_A"), ("14", "ENC3_B"), ("13", "ENC3_SW"), ("12", "SW3_IN"),
    ]
    for pin_num, net in input_pins:
        px, py = sch.pin_pos("U1", pin_num)
        sch.wire(px, py, px + 22.86, py)
        sch.label(net, px + 22.86, py, angle=0)

    # Firmware & Architecture Notes below U1
    sch.notes.append(TextNote(24, 304, "FIRMWARE & CONTROL LOGIC SPECIFICATION:", 1.8, True, "#0f172a"))
    sch.notes.append(TextNote(24, 310, "1. Brightness: Rotary encoder A/B (consecutive GP pairs for RP2040 PIO quadrature) adjusts brightness", 1.45, False, "#334155"))
    sch.notes.append(TextNote(24, 314.5, "   from LOW (min visible level, e.g. 1%) to MAX (100%). Apply gamma (~2.2) for smooth visual dimming.", 1.45, False, "#334155"))
    sch.notes.append(TextNote(24, 320, "2. Dual On/Off Toggle (3-Way Switch Behavior per Circuit):", 1.45, True, "#334155"))
    sch.notes.append(TextNote(24, 324.5, "   - Encoder Push-Button (ENCn_SW, active-LOW): Toggle channel ON/OFF on falling edge (~30ms debounce).", 1.45, False, "#334155"))
    sch.notes.append(TextNote(24, 329, "   - External On/Off Switch (SWn_IN, dry contact): Toggle channel ON/OFF on ANY edge (rising or falling,", 1.45, False, "#334155"))
    sch.notes.append(TextNote(24, 333.5, "     ~50ms debounce) so flipping the wall/toggle switch always toggles the light state.", 1.45, False, "#334155"))
    sch.notes.append(TextNote(24, 339, "3. PWM Output: Active-HIGH (GPIO HIGH = NPN ON -> P-MOSFET ON; GPIO LOW / Hi-Z at boot = OFF).", 1.45, False, "#334155"))
    sch.notes.append(TextNote(24, 343.5, "   Recommended PWM frequency: 500 Hz - 2 kHz (clean turn-off w/ 1k pull-up; GP26=5A, GP27=5B, GP28=6A).", 1.45, False, "#334155"))
    sch.notes.append(TextNote(24, 351, "CHANNEL PIN MAP SUMMARY:", 1.6, True, "#0f172a"))
    sch.notes.append(TextNote(24, 356, "CH1: ENC1_A=GP0,  ENC1_B=GP1,  ENC1_SW=GP2,  SW1_IN=GP3   ->  PWM_CH1=GP26 (PWM5A)", 1.4, False, "#1e40af"))
    sch.notes.append(TextNote(24, 360.5, "CH2: ENC2_A=GP4,  ENC2_B=GP5,  ENC2_SW=GP6,  SW2_IN=GP7   ->  PWM_CH2=GP27 (PWM5B)", 1.4, False, "#1e40af"))
    sch.notes.append(TextNote(24, 365, "CH3: ENC3_A=GP8,  ENC3_B=GP9,  ENC3_SW=GP10, SW3_IN=GP11  ->  PWM_CH3=GP28 (PWM6A)", 1.4, False, "#1e40af"))

    # =======================================================================
    # SECTION 3: USER CONTROLS — 3 IDENTICAL CHANNELS (x = 220..384, y = 16..404)
    # =======================================================================
    for ch in (1, 2, 3):
        y_base = 35.56 + (ch - 1) * 124.46  # 35.56, 160.02, 284.48
        # Sub-frame for each channel
        sch.boxes.append(BoxFrame(
            226, y_base - 8.0, 378, y_base + 111.0,
            f"CHANNEL {ch} INPUTS (ENCODER + PUSH SWITCH + EXT ON/OFF)",
            "#ffffff", "#94a3b8",
        ))

        # Place Rotary Encoder SW1..SW3
        enc_x = 243.84
        enc_y = y_base + 27.94
        enc_ref = f"SW{ch}"
        sch.add_sym(SymbolInst(
            ref=enc_ref, value="EC11E", lib_id="Device:RotaryEncoder_Switch",
            x=enc_x, y=enc_y, rot=0,
            footprint="Rotary_Encoder:RotaryEncoder_Alps_EC11E-Switch_Vertical_H20mm",
            ref_offset=(0.0, -17.5), val_offset=(0.0, -14.6),
            ref_justify="center", val_justify="center",
            mpn="EC11E15244G1", description="Rotary Encoder w/ Push-Button Switch (EC11E)",
        ))
        # Encoder commons C & S2 to GND
        p_c = sch.pin_pos(enc_ref, "C")
        p_s2 = sch.pin_pos(enc_ref, "S2")
        y_enc_gnd = p_c[1] + 5.08
        sch.wire(p_c[0], p_c[1], p_c[0], y_enc_gnd)
        sch.wire(p_s2[0], p_s2[1], p_s2[0], y_enc_gnd)
        sch.wire(p_c[0], y_enc_gnd, p_s2[0], y_enc_gnd)
        sch.junc(enc_x - 2.54, y_enc_gnd)
        sch.add_power("GND", enc_x - 2.54, y_enc_gnd)

        # Place External On/Off Switch Connector J2..J4
        j_sw_ref = f"J{ch + 1}"
        j_sw_x = 243.84
        j_sw_y = y_base + 86.36
        sch.add_sym(SymbolInst(
            ref=j_sw_ref, value=f"EXT_SW{ch}", lib_id="Connector:Conn_01x02",
            x=j_sw_x, y=j_sw_y, rot=0,
            footprint="Connector_JST:JST_XH_B2B-XH-A_1x02_P2.50mm_Vertical",
            ref_offset=(-2.5, -7.2), val_offset=(-2.5, 8.2),
            ref_justify="left", val_justify="left",
            mpn="B2B-XH-A", description="2-Pin JST-XH Header for External On/Off Toggle Switch",
        ))
        p_sw_in = sch.pin_pos(j_sw_ref, "1")   # (248.92, j_sw_y - 2.54)
        p_sw_gnd = sch.pin_pos(j_sw_ref, "2")  # (248.92, j_sw_y + 2.54)
        sch.wire_pts([p_sw_gnd, (256.54, p_sw_gnd[1]), (256.54, p_sw_gnd[1] + 7.62)])
        sch.add_power("GND", 256.54, p_sw_gnd[1] + 7.62)

        # 4 RC Filter tracks for this channel:
        #   Track 0: ENC_A  (10nF)
        #   Track 1: ENC_B  (10nF)
        #   Track 2: ENC_SW (100nF)
        #   Track 3: SW_IN  (100nF)
        tracks = [
            (sch.pin_pos(enc_ref, "A"),  y_base + 10.16, f"ENC{ch}_A",  "10nF",  1),
            (sch.pin_pos(enc_ref, "B"),  y_base + 30.48, f"ENC{ch}_B",  "10nF",  2),
            (sch.pin_pos(enc_ref, "S1"), y_base + 55.88, f"ENC{ch}_SW", "100nF", 3),
            (p_sw_in,                    y_base + 83.82, f"SW{ch}_IN",  "100nF", 4),
        ]

        # Shared vertical +3V3 rail and GND rail for clean zero-crossing routing
        x_3v3_rail = 276.86
        x_pu_node = 294.64
        x_rser = 312.42
        x_cap = 330.20
        x_gnd_rail = 342.90
        x_lbl = 353.06

        # Vertical +3V3 rail for this channel's 4 pull-ups
        sch.wire(x_3v3_rail, y_base + 2.54, x_3v3_rail, y_base + 91.44)
        sch.add_power("+3V3", x_3v3_rail, y_base + 2.54)

        # Vertical GND rail for this channel's 4 filter caps (starts exactly at C_1 bottom wire)
        sch.wire(x_gnd_rail, y_base + 22.86, x_gnd_rail, y_base + 101.60)
        sch.add_power("GND", x_gnd_rail, y_base + 101.60)

        for (src_pt, y_trk, net_name, cap_val, idx) in tracks:
            r_pu_ref = f"R{ch}{idx}"       # R11..R14, R21..R24, R31..R34
            r_ser_ref = f"R{ch}{idx + 4}"  # R15..R18, R25..R28, R35..R38
            c_ref = f"C{ch}{idx}"          # C11..C14, C21..C24, C31..C34

            # Route from switch/encoder pin cleanly to (x_pu_node, y_trk)
            x_jog = 261.62 + (idx % 2) * 5.08
            if abs(src_pt[1] - y_trk) < 0.01:
                sch.wire(src_pt[0], src_pt[1], x_pu_node, y_trk)
            else:
                sch.wire_pts([src_pt, (x_jog, src_pt[1]), (x_jog, y_trk), (x_pu_node, y_trk)])

            # Horizontal 10k pull-up resistor between x_3v3_rail and x_pu_node at y_trk + 7.62
            y_pu = y_trk + 7.62
            sch.add_sym(SymbolInst(
                ref=r_pu_ref, value="10k", lib_id="Device:R",
                x=285.75, y=y_pu, rot=90,
                footprint="Resistor_SMD:R_0805_2012Metric",
                ref_offset=(0.0, -2.8), val_offset=(0.0, 2.8),
                ref_justify="center", val_justify="center",
                mpn="RC0805FR-0710KL", description="10k 1% 0805 Pull-Up Resistor",
            ))
            # rot=90: Pin 1 is at (-3.81, 0), Pin 2 is at (+3.81, 0)
            sch.wire(x_3v3_rail, y_pu, *sch.pin_pos(r_pu_ref, "1"))
            sch.junc(x_3v3_rail, y_pu)
            sch.wire_pts([sch.pin_pos(r_pu_ref, "2"), (x_pu_node, y_pu), (x_pu_node, y_trk)])
            sch.junc(x_pu_node, y_trk)

            # Horizontal 1k series resistor at (x_rser, y_trk)
            sch.add_sym(SymbolInst(
                ref=r_ser_ref, value="1k", lib_id="Device:R",
                x=x_rser, y=y_trk, rot=90,
                footprint="Resistor_SMD:R_0805_2012Metric",
                ref_offset=(0.0, -2.8), val_offset=(0.0, 2.8),
                ref_justify="center", val_justify="center",
                mpn="RC0805FR-071KL", description="1k 1% 0805 Debounce/ESD Series Resistor",
            ))
            sch.wire(x_pu_node, y_trk, *sch.pin_pos(r_ser_ref, "1"))
            sch.wire(*sch.pin_pos(r_ser_ref, "2"), x_lbl, y_trk)

            # Filter capacitor from (x_cap, y_trk) to x_gnd_rail
            y_cap = y_trk + 7.62
            sch.add_sym(SymbolInst(
                ref=c_ref, value=cap_val, lib_id="Device:C",
                x=x_cap, y=y_cap, rot=0,
                footprint="Capacitor_SMD:C_0805_2012Metric",
                ref_offset=(-2.4, -1.2), val_offset=(-2.4, 1.8),
                ref_justify="right", val_justify="right",
                mpn="CL21B103KBANNNC" if cap_val == "10nF" else "CL21B104KBCNNNC",
                description=f"{cap_val} 50V X7R Debounce Filter Capacitor (0805)",
            ))
            sch.wire(x_cap, y_trk, *sch.pin_pos(c_ref, "1"))
            sch.junc(x_cap, y_trk)
            c_p2 = sch.pin_pos(c_ref, "2")
            sch.wire_pts([c_p2, (x_cap, y_trk + 12.70), (x_gnd_rail, y_trk + 12.70)])
            sch.junc(x_gnd_rail, y_trk + 12.70)

            # Net label to RP2040-Zero
            sch.label(net_name, x_lbl, y_trk, angle=0)

    # =======================================================================
    # SECTION 4: HIGH-SIDE PWM MOSFET DRIVERS — 3 IDENTICAL CHANNELS (x = 392..578, y = 16..354)
    # Simplified NPN (MMBT4401) -> P-MOSFET (AOD21357) High-Side Driver
    # =======================================================================
    for ch in (1, 2, 3):
        y_top = 35.56 + (ch - 1) * 109.22  # 35.56, 144.78, 254.00
        y_12_ch = y_top + 12.70            # Local +12V bus for channel
        y_gnd_ch = y_top + 83.82           # Local GND bus for channel

        sch.boxes.append(BoxFrame(
            398, y_top - 7.0, 572, y_top + 96.0,
            f"LIGHT CIRCUIT {ch} — HIGH-SIDE PWM DRIVER (NPN + AOD21357 P-MOSFET)",
            "#ffffff", "#94a3b8",
        ))

        # Horizontal +12V rail & GND rail across the driver stage
        x_rpd = 419.10
        x_drv = 469.90
        x_cdec = 492.76
        qpwr_x = 520.70
        x_dfly = qpwr_x + 2.54  # 523.24 (exact AOD21357 S/D X)

        sch.wire(x_drv, y_12_ch, x_dfly, y_12_ch)
        sch.add_power("+12V", x_cdec, y_12_ch - 5.08)
        sch.wire(x_cdec, y_12_ch - 5.08, x_cdec, y_12_ch)
        sch.junc(x_cdec, y_12_ch)

        sch.wire(x_rpd, y_gnd_ch, 546.10, y_gnd_ch)
        sch.add_power("GND", x_cdec, y_gnd_ch)
        sch.junc(x_cdec, y_gnd_ch)

        # Local 100nF 50V decoupling cap C101/C201/C301
        c_dec = f"C{ch}01"
        sch.add_sym(SymbolInst(
            ref=c_dec, value="100nF/50V", lib_id="Device:C",
            x=x_cdec, y=y_12_ch + 15.24, rot=0,
            footprint="Capacitor_SMD:C_0805_2012Metric",
            ref_offset=(2.6, -1.4), val_offset=(2.6, 1.8),
            mpn="CL21B104KBCNNNC", description="100nF 50V Local +12V Decoupling Capacitor",
        ))
        sch.wire(x_cdec, y_12_ch, *sch.pin_pos(c_dec, "1"))
        sch.wire(*sch.pin_pos(c_dec, "2"), x_cdec, y_12_ch + 25.40)
        sch.add_power("GND", x_cdec, y_12_ch + 25.40)

        # --- Stage A: NPN Driver (R_pd, R_b, MMBT4401, R_pu) ---
        y_pwm = y_top + 60.96
        r_b = f"R{ch}01"
        r_pd = f"R{ch}02"
        r_pu = f"R{ch}03"
        r_g = f"R{ch}04"
        q_drv = f"Q{ch}1"
        q_pwr = f"Q{ch}2"
        d_fly = f"D{ch}01"
        j_out = f"J{ch + 4}"  # J5, J6, J7

        # PWM input label
        sch.label(f"PWM_CH{ch}", 403.86, y_pwm, angle=0)

        # R_pd (10k) vertical boot-safe pull-down on PWM input (before R_b so no divider loss)
        sch.add_sym(SymbolInst(
            ref=r_pd, value="10k", lib_id="Device:R",
            x=x_rpd, y=y_pwm + 11.43, rot=0,
            footprint="Resistor_SMD:R_0805_2012Metric",
            ref_offset=(-2.2, -1.2), val_offset=(-2.2, 1.8),
            ref_justify="right", val_justify="right",
            mpn="RC0805FR-0710KL", description="10k 1% 0805 Boot-Safe PWM Pull-Down Resistor",
        ))

        # R_b (1k) horizontal base resistor (~2.6mA base drive @ 3.3V)
        sch.add_sym(SymbolInst(
            ref=r_b, value="1k", lib_id="Device:R",
            x=439.42, y=y_pwm, rot=90,
            footprint="Resistor_SMD:R_0805_2012Metric",
            ref_offset=(0.0, -2.8), val_offset=(0.0, 2.8),
            ref_justify="center", val_justify="center",
            mpn="RC0805FR-071KL", description="1k 1% 0805 NPN Base Current-Limiting Resistor",
        ))
        sch.wire(403.86, y_pwm, *sch.pin_pos(r_b, "1"))
        sch.wire(x_rpd, y_pwm, *sch.pin_pos(r_pd, "1"))
        sch.junc(x_rpd, y_pwm)
        sch.wire(*sch.pin_pos(r_pd, "2"), x_rpd, y_gnd_ch)

        # Q_drv (MMBT4401 NPN): Pin 1 Base (-5.08, 0), Pin 3 Collector (+2.54, +5.08), Pin 2 Emitter (+2.54, -5.08)
        qdrv_x = x_drv - 2.54  # 467.36 -> C & E align at x_drv = 469.90
        qdrv_y = y_pwm
        sch.add_sym(SymbolInst(
            ref=q_drv, value="MMBT4401", lib_id="Transistor_BJT:MMBT4401",
            x=qdrv_x, y=qdrv_y, rot=0,
            footprint="Package_TO_SOT_SMD:SOT-23",
            ref_offset=(4.8, -1.5), val_offset=(4.8, 1.8),
            mpn="MMBT4401LT1G", description="40V 600mA NPN Transistor (High-Side Gate Driver, SOT-23)",
        ))
        sch.wire(*sch.pin_pos(r_b, "2"), *sch.pin_pos(q_drv, "1"))

        # Q_drv Emitter (Pin 2) -> GND
        qdrv_e = sch.pin_pos(q_drv, "2")
        sch.wire(*qdrv_e, x_drv, y_gnd_ch)
        sch.junc(x_drv, y_gnd_ch)

        # R_pu (1k 0.25W) vertical pull-up from +12V to Q_drv Collector (Pin 3)
        qdrv_c = sch.pin_pos(q_drv, "3")
        sch.add_sym(SymbolInst(
            ref=r_pu, value="1k 0.25W", lib_id="Device:R",
            x=x_drv, y=y_12_ch + 13.97, rot=0,
            footprint="Resistor_SMD:R_1206_3216Metric",
            ref_offset=(-2.4, -1.2), val_offset=(-2.4, 1.8),
            ref_justify="right", val_justify="right",
            mpn="RC1206FR-071KL", description="1k 0.25W 1206 Gate Pull-Up Resistor (12mA @ 12V)",
        ))
        sch.wire(x_drv, y_12_ch, *sch.pin_pos(r_pu, "1"))
        sch.wire(*sch.pin_pos(r_pu, "2"), *qdrv_c)

        # --- Stage B: Gate Resistor R_g (100R) -> AOD21357 P-MOSFET + SS34 Flyback + Output ---
        y_gate = y_top + 48.26
        sch.add_sym(SymbolInst(
            ref=r_g, value="100R", lib_id="Device:R",
            x=492.76, y=y_gate, rot=90,
            footprint="Resistor_SMD:R_0805_2012Metric",
            ref_offset=(0.0, -2.8), val_offset=(0.0, 2.8),
            ref_justify="center", val_justify="center",
            mpn="RC0805FR-07100RL", description="100R 1% 0805 Power MOSFET Gate Resistor (120mA peak)",
        ))
        sch.wire(x_drv, y_gate, *sch.pin_pos(r_g, "1"))
        sch.junc(x_drv, y_gate)

        # Q_pwr: AOD21357 P-Channel MOSFET (Pin 1 G left, Pin 3 S TOP, Pin 2 D BOTTOM)
        sch.add_sym(SymbolInst(
            ref=q_pwr, value="AOD21357", lib_id="Transistor_FET:AOD21357",
            x=qpwr_x, y=y_gate, rot=0,
            footprint="Package_TO_SOT_SMD:TO-252-2",
            ref_offset=(5.5, -1.8), val_offset=(5.5, 1.8),
            mpn="AOD21357", description="30V 70A 8mOhm P-Channel Power MOSFET (TO-252 / DPAK)",
        ))
        sch.wire(*sch.pin_pos(r_g, "2"), *sch.pin_pos(q_pwr, "1"))

        # Source (Pin 3) -> +12V
        qpwr_s = sch.pin_pos(q_pwr, "3")
        sch.wire(*qpwr_s, x_dfly, y_12_ch)

        # Drain (Pin 2) -> OUT_CHn+ -> D_fly (SS34) + Output Terminal J5..J7
        qpwr_d = sch.pin_pos(q_pwr, "2")
        y_out = y_top + 60.96
        sch.wire(*qpwr_d, x_dfly, y_out)

        # Flyback Schottky D101/D201/D301 (SS34): Cathode TOP -> OUT_CHn+, Anode BOTTOM -> GND
        sch.add_sym(SymbolInst(
            ref=d_fly, value="SS34", lib_id="Device:D_Schottky",
            x=x_dfly, y=y_out + 11.43, rot=270,
            footprint="Diode_SMD:D_SMC",
            ref_offset=(-3.0, -1.4), val_offset=(-3.0, 1.8),
            ref_justify="right", val_justify="right",
            mpn="SS34", description="3A 40V Schottky Freewheeling Diode (Inductive Load Protection)",
        ))
        sch.wire(x_dfly, y_out, *sch.pin_pos(d_fly, "1"))
        sch.junc(x_dfly, y_out)
        sch.wire(*sch.pin_pos(d_fly, "2"), x_dfly, y_gnd_ch)
        sch.junc(x_dfly, y_gnd_ch)

        # Output Screw Terminal J5..J7 (Pin 1 = OUT_CHn+, Pin 2 = GND)
        jout_x = 556.26
        jout_y = y_out + 2.54  # Pin 1 aligns with y_out
        sch.add_sym(SymbolInst(
            ref=j_out, value=f"LIGHT_CH{ch}", lib_id="Connector:Screw_Terminal_01x02",
            x=jout_x, y=jout_y, rot=0,
            footprint="TerminalBlock_Phoenix:TerminalBlock_Phoenix_MKDS-1,5-2-5.08_1x02_P5.08mm_Horizontal",
            ref_offset=(0.0, -7.2), val_offset=(0.0, 8.2),
            ref_justify="center", val_justify="center",
            mpn="1729128", description=f"2-Pos 5.08mm Screw Terminal — Light Circuit {ch} Output",
        ))
        jout_p1 = sch.pin_pos(j_out, "1")  # (551.18, y_out)
        jout_p2 = sch.pin_pos(j_out, "2")  # (551.18, y_out + 5.08)
        sch.wire(x_dfly, y_out, *jout_p1)
        sch.label(f"OUT_CH{ch}+", 530.86, y_out, angle=0)
        sch.wire_pts([jout_p2, (546.10, jout_p2[1]), (546.10, y_gnd_ch)])

    return sch


# ---------------------------------------------------------------------------
# KiCad 8 (.kicad_sch + .kicad_pro) Serializer
# ---------------------------------------------------------------------------

def _emit_lib_symbol(ls: LibSymbol) -> str:
    lines: List[str] = []
    lines.append(f'    (symbol "{esc_kicad(ls.lib_id)}"')
    if ls.is_power:
        lines.append("      (power)")
    if ls.hide_pin_numbers:
        lines.append("      (pin_numbers hide)")
    pn_hide = " hide" if ls.hide_pin_names else ""
    lines.append(f"      (pin_names (offset {fmt(ls.pin_names_offset)}){pn_hide})")
    lines.append("      (exclude_from_sim no)")
    lines.append("      (in_bom yes)")
    lines.append("      (on_board yes)")

    # Standard library properties
    lines.append(f'      (property "Reference" "{esc_kicad(ls.ref_prefix)}" (at 0 2.54 0) (effects (font (size 1.27 1.27))))')
    lines.append(f'      (property "Value" "{esc_kicad(ls.short_name)}" (at 0 -2.54 0) (effects (font (size 1.27 1.27))))')
    lines.append('      (property "Footprint" "" (at 0 0 0) (effects (font (size 1.27 1.27)) (hide yes)))')
    lines.append('      (property "Datasheet" "~" (at 0 0 0) (effects (font (size 1.27 1.27)) (hide yes)))')

    # Unit 0 graphics
    lines.append(f'      (symbol "{esc_kicad(ls.short_name)}_0_1"')
    for g in ls.graphics:
        d = g.data
        w = fmt(d.get("width", 0.254))
        st_type = "dash" if d.get("stroke_dash") else "default"
        fill = d.get("fill", "none")
        if g.kind == "rect":
            lines.append(
                f'        (rectangle (start {fmt(d["x1"])} {fmt(d["y1"])}) (end {fmt(d["x2"])} {fmt(d["y2"])}) '
                f'(stroke (width {w}) (type {st_type})) (fill (type {fill})))'
            )
        elif g.kind == "circle":
            lines.append(
                f'        (circle (center {fmt(d["cx"])} {fmt(d["cy"])}) (radius {fmt(d["r"])}) '
                f'(stroke (width {w}) (type {st_type})) (fill (type {fill})))'
            )
        elif g.kind == "poly":
            pts_str = " ".join(f"(xy {fmt(px)} {fmt(py)})" for px, py in d["pts"])
            lines.append(
                f'        (polyline (pts {pts_str}) (stroke (width {w}) (type {st_type})) (fill (type {fill})))'
            )
        elif g.kind == "text":
            sz = fmt(d.get("size", 1.27))
            lines.append(
                f'        (text "{esc_kicad(d["text"])}" (exclude_from_sim no) (at {fmt(d["x"])} {fmt(d["y"])} 0) '
                f'(effects (font (size {sz} {sz}))))'
            )
    lines.append("      )")

    # Unit 1 pins
    lines.append(f'      (symbol "{esc_kicad(ls.short_name)}_1_1"')
    for p in ls.pins:
        lines.append(
            f'        (pin {p.etype} line (at {fmt(p.x)} {fmt(p.y)} {p.angle}) (length {fmt(p.length)})'
        )
        lines.append(f'          (name "{esc_kicad(p.name)}" (effects (font (size 1.27 1.27))))')
        lines.append(f'          (number "{esc_kicad(p.number)}" (effects (font (size 1.27 1.27))))')
        lines.append("        )")
    lines.append("      )")
    lines.append("    )")
    return "\n".join(lines)


def serialize_kicad_sch(sch: Schematic) -> str:
    out: List[str] = []
    out.append("(kicad_sch")
    out.append("  (version 20231120)")
    out.append('  (generator "eeschema")')
    out.append('  (generator_version "8.0")')
    out.append(f'  (uuid "{sch.root_uuid}")')
    out.append('  (paper "A2")')
    out.append("  (title_block")
    out.append('    (title "RP2040-Zero 3-Channel High-Side PWM Light Controller")')
    out.append('    (date "2026-12-19")')
    out.append('    (rev "1.0")')
    out.append('    (company "Light Controller Project")')
    out.append('    (comment 1 "MCU: Waveshare RP2040-Zero | Supply: 12V DC -> L7805 -> 5V (SS14 protected)")')
    out.append('    (comment 2 "Outputs: 3x AOD21357 30V P-Channel MOSFET w/ MMBT4401 NPN Gate Driver & SS34 Flyback")')
    out.append('    (comment 3 "Controls: 3x EC11E Rotary Encoder+Push Switch + 3x Ext On/Off Switch (Dual-Toggle)")')
    out.append("  )")

    # lib_symbols (only emit symbols actually used)
    used_libs = sorted({s.lib_id for s in sch.symbols})
    out.append("  (lib_symbols")
    for lid in used_libs:
        out.append(_emit_lib_symbol(sch.lib[lid]))
    out.append("  )")

    # Grouping boxes as KiCad graphical rectangles + header text
    for i, b in enumerate(sch.boxes):
        out.append(
            f'  (rectangle (start {fmt(b.x1)} {fmt(b.y1)}) (end {fmt(b.x2)} {fmt(b.y2)}) '
            f'(stroke (width 0.25) (type dash) (color 100 116 139 1)) (fill (type none)) '
            f'(uuid "{det_uuid(f"box-{i}")}"))'
        )
        out.append(
            f'  (text "{esc_kicad(b.title)}" (exclude_from_sim no) (at {fmt(b.x1 + 2.5)} {fmt(b.y1 + 4.0)} 0) '
            f'(effects (font (size 2.0 2.0) (bold yes)) (justify left)) (uuid "{det_uuid(f"boxtitle-{i}")}"))'
        )

    # Notes
    for i, n in enumerate(sch.notes):
        bold_s = " (bold yes)" if n.bold else ""
        out.append(
            f'  (text "{esc_kicad(n.text)}" (exclude_from_sim no) (at {fmt(n.x)} {fmt(n.y)} 0) '
            f'(effects (font (size {fmt(n.size)} {fmt(n.size)}){bold_s}) (justify left)) '
            f'(uuid "{det_uuid(f"note-{i}")}"))'
        )

    # Junctions
    for i, j in enumerate(sch.junctions):
        out.append(
            f'  (junction (at {fmt(j.x)} {fmt(j.y)}) (diameter 0) (color 0 0 0 0) (uuid "{det_uuid(f"junc-{i}")}"))'
        )

    # No-connects
    for i, nc in enumerate(sch.no_connects):
        out.append(
            f'  (no_connect (at {fmt(nc.x)} {fmt(nc.y)}) (uuid "{det_uuid(f"nc-{i}")}"))'
        )

    # Wires
    for i, w in enumerate(sch.wires):
        out.append(
            f'  (wire (pts (xy {fmt(w.x1)} {fmt(w.y1)}) (xy {fmt(w.x2)} {fmt(w.y2)})) '
            f'(stroke (width 0) (type default)) (uuid "{det_uuid(f"wire-{i}")}"))'
        )

    # Net Labels
    for i, lb in enumerate(sch.labels):
        just = "right" if lb.angle == 180 else "left"
        out.append(
            f'  (label "{esc_kicad(lb.name)}" (at {fmt(lb.x)} {fmt(lb.y)} 0) (fields_autoplaced yes) '
            f'(effects (font (size 1.4 1.4)) (justify {just} bottom)) (uuid "{det_uuid(f"lbl-{i}")}"))'
        )

    # Symbol Instances
    for s in sch.symbols:
        ls = sch.lib[s.lib_id]
        in_bom = "no" if ls.is_power else "yes"
        on_board = "no" if ls.is_power else "yes"
        rx, ry = s.x + s.ref_offset[0], s.y + s.ref_offset[1]
        vx, vy = s.x + s.val_offset[0], s.y + s.val_offset[1]
        r_hide = " (hide yes)" if s.hide_ref else ""
        v_hide = " (hide yes)" if s.hide_val else ""
        r_just = "" if s.ref_justify == "center" else f" (justify {s.ref_justify})"
        v_just = "" if s.val_justify == "center" else f" (justify {s.val_justify})"

        out.append(f'  (symbol (lib_id "{esc_kicad(s.lib_id)}") (at {fmt(s.x)} {fmt(s.y)} {s.rot}) (unit 1)')
        out.append(f"    (exclude_from_sim no) (in_bom {in_bom}) (on_board {on_board}) (dnp no)")
        out.append(f'    (uuid "{det_uuid(f"sym-{s.ref}")}")')
        out.append(
            f'    (property "Reference" "{esc_kicad(s.ref)}" (at {fmt(rx)} {fmt(ry)} 0) '
            f'(effects (font (size 1.27 1.27)){r_just}{r_hide}))'
        )
        out.append(
            f'    (property "Value" "{esc_kicad(s.value)}" (at {fmt(vx)} {fmt(vy)} 0) '
            f'(effects (font (size 1.27 1.27)){v_just}{v_hide}))'
        )
        out.append(
            f'    (property "Footprint" "{esc_kicad(s.footprint)}" (at {fmt(s.x)} {fmt(s.y)} 0) '
            f'(effects (font (size 1.27 1.27)) (hide yes)))'
        )
        out.append(
            f'    (property "Datasheet" "{esc_kicad(s.datasheet)}" (at {fmt(s.x)} {fmt(s.y)} 0) '
            f'(effects (font (size 1.27 1.27)) (hide yes)))'
        )
        if s.mpn:
            out.append(
                f'    (property "MPN" "{esc_kicad(s.mpn)}" (at {fmt(s.x)} {fmt(s.y)} 0) '
                f'(effects (font (size 1.27 1.27)) (hide yes)))'
            )
        for p in ls.pins:
            out.append(f'    (pin "{esc_kicad(p.number)}" (uuid "{det_uuid(f"pin-{s.ref}-{p.number}")}"))')
        out.append("    (instances")
        out.append(f'      (project "{esc_kicad(sch.project_name)}"')
        out.append(f'        (path "/{sch.root_uuid}" (reference "{esc_kicad(s.ref)}") (unit 1))')
        out.append("      )")
        out.append("    )")
        out.append("  )")

    out.append("  (sheet_instances")
    out.append('    (path "/" (page "1"))')
    out.append("  )")
    out.append(")")
    return "\n".join(out) + "\n"


def serialize_kicad_pro(project_name: str) -> str:
    pro = {
        "board": {"design_settings": {}, "layer_presets": [], "viewports": []},
        "boards": [],
        "cvpcb": {"equivalence_files": []},
        "erc": {"erc_exclusions": [], "meta": {"version": 0}, "pin_map": [], "rule_severities": {}},
        "libraries": {"pinned_footprint_libs": [], "pinned_symbol_libs": []},
        "meta": {"filename": f"{project_name}.kicad_pro", "version": 1},
        "net_settings": {"classes": [{"name": "Default", "track_width": 0.25}, {"name": "Power", "track_width": 1.5}]},
        "pcbnew": {"last_paths": {}, "page_layout_descr_file": ""},
        "schematic": {
            "annotate_start_num": 0,
            "drawing": {
                "dashed_lines_dash_length_ratio": 12.0,
                "dashed_lines_gap_length_ratio": 3.0,
                "default_line_thickness": 6.0,
                "default_text_size": 50.0,
                "field_names": [],
                "intersheets_ref_own_page": False,
                "intersheets_ref_prefix": "",
                "intersheets_ref_short": False,
                "intersheets_ref_show": False,
                "intersheets_ref_suffix": "",
                "junction_size_choice": 3,
                "label_size_ratio": 0.375,
                "pin_symbol_size": 25.0,
                "text_offset_ratio": 0.15,
            },
            "meta": {"version": 1},
        },
        "sheets": [[det_uuid("root-schematic"), "Root"]],
        "text_variables": {},
    }
    return json.dumps(pro, indent=2) + "\n"


# ---------------------------------------------------------------------------
# Synchronized Publication-Grade SVG Renderer (Direct from Schematic Model)
# ---------------------------------------------------------------------------

def render_svg(sch: Schematic) -> str:
    W, H = 594.0, 420.0
    svg: List[str] = []
    svg.append(
        f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {W} {H}" '
        f'width="{W}mm" height="{H}mm" font-family="DejaVu Sans, Liberation Sans, Arial, sans-serif">'
    )
    svg.append("  <defs>")
    svg.append("    <style>")
    svg.append("      .wire { stroke: #15803d; stroke-width: 0.42; stroke-linecap: round; fill: none; }")
    svg.append("      .sym-stroke { stroke: #7f1d1d; stroke-width: 0.38; stroke-linecap: round; stroke-linejoin: round; fill: none; }")
    svg.append("      .sym-bg { stroke: #7f1d1d; stroke-width: 0.40; stroke-linecap: round; stroke-linejoin: round; fill: #fef9c3; }")
    svg.append("      .sym-solid { stroke: #7f1d1d; stroke-width: 0.25; fill: #7f1d1d; }")
    svg.append("      .pwr-stroke { stroke: #b91c1c; stroke-width: 0.42; stroke-linecap: round; stroke-linejoin: round; fill: none; }")
    svg.append("      .pin-line { stroke: #7f1d1d; stroke-width: 0.34; stroke-linecap: round; }")
    svg.append("      .pin-name { font-size: 2.1px; fill: #0369a1; font-family: DejaVu Sans Mono, monospace; }")
    svg.append("      .pin-num { font-size: 1.8px; fill: #991b1b; }")
    svg.append("      .ref-txt { font-size: 2.3px; font-weight: 700; fill: #0f172a; }")
    svg.append("      .val-txt { font-size: 2.15px; fill: #1e3a8a; }")
    svg.append("      .pwr-txt { font-size: 2.3px; font-weight: 700; fill: #b91c1c; }")
    svg.append("      .lbl-txt { font-size: 2.3px; font-weight: 700; fill: #1d4ed8; font-family: DejaVu Sans Mono, monospace; }")
    svg.append("      .box-title { font-size: 3.1px; font-weight: 700; fill: #1e293b; letter-spacing: 0.15px; }")
    svg.append("    </style>")
    svg.append("  </defs>")

    # White sheet + outer schematic border
    svg.append(f'  <rect x="0" y="0" width="{W}" height="{H}" fill="#ffffff"/>')
    svg.append(f'  <rect x="8" y="8" width="{W - 16}" height="{H - 16}" fill="none" stroke="#1e293b" stroke-width="0.65"/>')
    svg.append(f'  <rect x="10.5" y="10.5" width="{W - 21}" height="{H - 21}" fill="none" stroke="#475569" stroke-width="0.25"/>')

    # 1. Section & Sub-section Frames
    for b in sch.boxes:
        is_sub = b.fill == "#ffffff"
        sw = "0.28" if is_sub else "0.42"
        dash = ' stroke-dasharray="2.5 1.5"' if is_sub else ""
        svg.append(
            f'  <rect x="{fmt(b.x1)}" y="{fmt(b.y1)}" width="{fmt(b.x2 - b.x1)}" height="{fmt(b.y2 - b.y1)}" '
            f'rx="2.0" fill="{b.fill}" stroke="{b.stroke}" stroke-width="{sw}"{dash}/>'
        )
        # Title header pill
        fs = "2.5" if is_sub else "3.1"
        tcolor = "#334155" if is_sub else "#0f172a"
        svg.append(
            f'  <text x="{fmt(b.x1 + 3.0)}" y="{fmt(b.y1 + (4.2 if is_sub else 5.2))}" '
            f'font-size="{fs}" font-weight="700" fill="{tcolor}">{esc_svg(b.title)}</text>'
        )

    # 2. Wires
    for w in sch.wires:
        svg.append(f'  <line class="wire" x1="{fmt(w.x1)}" y1="{fmt(w.y1)}" x2="{fmt(w.x2)}" y2="{fmt(w.y2)}"/>')

    # 3. Symbols
    for s in sch.symbols:
        ls = sch.lib[s.lib_id]
        stroke_cls = "pwr-stroke" if ls.is_power else "sym-stroke"

        # Draw graphics
        for g in ls.graphics:
            d = g.data
            fill_t = d.get("fill", "none")
            if g.kind == "rect":
                p1 = local_to_sheet(d["x1"], d["y1"], s.x, s.y, s.rot)
                p2 = local_to_sheet(d["x2"], d["y2"], s.x, s.y, s.rot)
                rx1, rx2 = min(p1[0], p2[0]), max(p1[0], p2[0])
                ry1, ry2 = min(p1[1], p2[1]), max(p1[1], p2[1])
                cls = "sym-bg" if fill_t == "background" else ("sym-solid" if fill_t == "outline" else stroke_cls)
                svg.append(
                    f'  <rect class="{cls}" x="{fmt(rx1)}" y="{fmt(ry1)}" '
                    f'width="{fmt(rx2 - rx1)}" height="{fmt(ry2 - ry1)}"/>'
                )
            elif g.kind == "circle":
                cx, cy = local_to_sheet(d["cx"], d["cy"], s.x, s.y, s.rot)
                cls = "sym-bg" if fill_t == "background" else stroke_cls
                svg.append(f'  <circle class="{cls}" cx="{fmt(cx)}" cy="{fmt(cy)}" r="{fmt(d["r"])}"/>')
            elif g.kind == "poly":
                pts = [local_to_sheet(px, py, s.x, s.y, s.rot) for px, py in d["pts"]]
                pts_s = " ".join(f"{fmt(px)},{fmt(py)}" for px, py in pts)
                cls = "sym-solid" if fill_t == "outline" else stroke_cls
                dash_a = ' stroke-dasharray="1.2 1.0"' if d.get("stroke_dash") else ""
                sw_extra = f' stroke-width="{fmt(d["width"] * 1.4)}"' if "width" in d and d["width"] > 0.34 else ""
                tag = "polygon" if fill_t == "outline" else "polyline"
                svg.append(f'  <{tag} class="{cls}" points="{pts_s}"{dash_a}{sw_extra}/>')
            elif g.kind == "text":
                tx, ty = local_to_sheet(d["x"], d["y"], s.x, s.y, s.rot)
                svg.append(
                    f'  <text x="{fmt(tx)}" y="{fmt(ty)}" font-size="{fmt(d.get("size", 1.4) * 1.4)}" '
                    f'fill="#475569" text-anchor="middle" dominant-baseline="central">{esc_svg(d["text"])}</text>'
                )

        # Draw pins
        for p in ls.pins:
            if p.length > 0:
                dx, dy = pin_dir_vector(p.angle)
                x1, y1 = local_to_sheet(p.x, p.y, s.x, s.y, s.rot)
                x2, y2 = local_to_sheet(p.x + dx * p.length, p.y + dy * p.length, s.x, s.y, s.rot)
                svg.append(f'  <line class="pin-line" x1="{fmt(x1)}" y1="{fmt(y1)}" x2="{fmt(x2)}" y2="{fmt(y2)}"/>')

                # Pin number & name (for IC / connector / transistor clarity)
                if not ls.hide_pin_numbers and not p.hide_num:
                    mx, my = (x1 + x2) / 2.0, (y1 + y2) / 2.0
                    # Offset slightly above horizontal pin or left of vertical pin
                    if abs(y1 - y2) < 0.01:
                        svg.append(
                            f'  <text class="pin-num" x="{fmt(mx)}" y="{fmt(my - 0.7)}" text-anchor="middle">{esc_svg(p.number)}</text>'
                        )
                    else:
                        svg.append(
                            f'  <text class="pin-num" x="{fmt(mx - 1.1)}" y="{fmt(my + 0.6)}" text-anchor="end">{esc_svg(p.number)}</text>'
                        )
                if not ls.hide_pin_names and not p.hide_name and p.name != "~":
                    # Place inside body near x2, y2
                    if abs(y1 - y2) < 0.01:
                        anchor = "start" if x2 > x1 else "end"
                        ox = 1.0 if x2 > x1 else -1.0
                        svg.append(
                            f'  <text class="pin-name" x="{fmt(x2 + ox)}" y="{fmt(y2 + 0.7)}" text-anchor="{anchor}">{esc_svg(p.name)}</text>'
                        )
                    else:
                        oy = -1.2 if y2 < y1 else 2.2
                        svg.append(
                            f'  <text class="pin-name" x="{fmt(x2)}" y="{fmt(y2 + oy)}" text-anchor="middle">{esc_svg(p.name)}</text>'
                        )

        # Reference & Value labels
        anchor_map = {"left": "start", "right": "end", "center": "middle"}
        if not s.hide_ref:
            rx, ry = s.x + s.ref_offset[0], s.y + s.ref_offset[1]
            svg.append(
                f'  <text class="ref-txt" x="{fmt(rx)}" y="{fmt(ry)}" '
                f'text-anchor="{anchor_map.get(s.ref_justify, "start")}" dominant-baseline="central">{esc_svg(s.ref)}</text>'
            )
        if not s.hide_val:
            vx, vy = s.x + s.val_offset[0], s.y + s.val_offset[1]
            cls = "pwr-txt" if ls.is_power else "val-txt"
            svg.append(
                f'  <text class="{cls}" x="{fmt(vx)}" y="{fmt(vy)}" '
                f'text-anchor="{anchor_map.get(s.val_justify, "start")}" dominant-baseline="central">{esc_svg(s.value)}</text>'
            )

    # 4. Junctions
    for j in sch.junctions:
        svg.append(f'  <circle cx="{fmt(j.x)}" cy="{fmt(j.y)}" r="0.85" fill="#15803d"/>')

    # 5. No-Connect crosses
    for nc in sch.no_connects:
        d = 1.15
        svg.append(
            f'  <line x1="{fmt(nc.x - d)}" y1="{fmt(nc.y - d)}" x2="{fmt(nc.x + d)}" y2="{fmt(nc.y + d)}" '
            f'stroke="#1d4ed8" stroke-width="0.35"/>'
        )
        svg.append(
            f'  <line x1="{fmt(nc.x - d)}" y1="{fmt(nc.y + d)}" x2="{fmt(nc.x + d)}" y2="{fmt(nc.y - d)}" '
            f'stroke="#1d4ed8" stroke-width="0.35"/>'
        )

    # 6. Net Labels (with subtle tag pill for clarity)
    for lb in sch.labels:
        is_left = lb.angle == 180
        anchor = "end" if is_left else "start"
        tx = lb.x - 1.2 if is_left else lb.x + 1.2
        svg.append(
            f'  <text class="lbl-txt" x="{fmt(tx)}" y="{fmt(lb.y - 0.9)}" text-anchor="{anchor}">{esc_svg(lb.name)}</text>'
        )

    # 7. Notes
    for n in sch.notes:
        fw = "700" if n.bold else "400"
        svg.append(
            f'  <text x="{fmt(n.x)}" y="{fmt(n.y)}" font-size="{fmt(n.size * 1.48)}" '
            f'font-weight="{fw}" fill="{n.color}">{esc_svg(n.text)}</text>'
        )

    # 8. Title Block (Bottom Right: x = 392..578, y = 360..404)
    tbx, tby, tbw, tbh = 392.0, 360.0, 186.0, 44.0
    svg.append(
        f'  <rect x="{tbx}" y="{tby}" width="{tbw}" height="{tbh}" fill="#f8fafc" stroke="#1e293b" stroke-width="0.55"/>'
    )
    svg.append(f'  <line x1="{tbx}" y1="{tby + 12}" x2="{tbx + tbw}" y2="{tby + 12}" stroke="#475569" stroke-width="0.3"/>')
    svg.append(f'  <line x1="{tbx}" y1="{tby + 25}" x2="{tbx + tbw}" y2="{tby + 25}" stroke="#475569" stroke-width="0.3"/>')
    svg.append(f'  <line x1="{tbx}" y1="{tby + 35}" x2="{tbx + tbw}" y2="{tby + 35}" stroke="#475569" stroke-width="0.3"/>')
    svg.append(f'  <line x1="{tbx + 122}" y1="{tby + 25}" x2="{tbx + 122}" y2="{tby + tbh}" stroke="#475569" stroke-width="0.3"/>')
    svg.append(f'  <line x1="{tbx + 154}" y1="{tby + 25}" x2="{tbx + 154}" y2="{tby + tbh}" stroke="#475569" stroke-width="0.3"/>')

    svg.append(f'  <text x="{tbx + 4}" y="{tby + 8}" font-size="4.4" font-weight="700" fill="#0f172a">RP2040-Zero 3-Channel PWM Light Controller</text>')
    svg.append(f'  <text x="{tbx + 4}" y="{tby + 17.5}" font-size="2.4" fill="#334155">12V DC High-Side Switching (3x MMBT4401 NPN + AOD21357 P-MOSFET)</text>')
    svg.append(f'  <text x="{tbx + 4}" y="{tby + 22.5}" font-size="2.4" fill="#334155">3x EC11E Rotary Encoder/Push + 3x Ext On/Off Switch | L7805 + SS14 Power Stage</text>')
    svg.append(f'  <text x="{tbx + 4}" y="{tby + 31.5}" font-size="2.3" fill="#475569">File: light-controller.kicad_sch</text>')
    svg.append(f'  <text x="{tbx + 4}" y="{tby + 40.5}" font-size="2.3" fill="#475569">Sheet: 1 / 1  (ISO A2 — 594 x 420 mm)</text>')
    svg.append(f'  <text x="{tbx + 125}" y="{tby + 31.5}" font-size="2.2" fill="#475569">Rev: 1.0</text>')
    svg.append(f'  <text x="{tbx + 125}" y="{tby + 40.5}" font-size="2.2" fill="#475569">ERC: PASS</text>')
    svg.append(f'  <text x="{tbx + 157}" y="{tby + 31.5}" font-size="2.2" fill="#475569">Date:</text>')
    svg.append(f'  <text x="{tbx + 157}" y="{tby + 40.5}" font-size="2.2" fill="#475569">2026-12-19</text>')

    svg.append("</svg>\n")
    return "\n".join(svg)


# ---------------------------------------------------------------------------
# Independent Netlist Extraction & ERC Verification
# ---------------------------------------------------------------------------

def _pt_on_segment(px: float, py: float, x1: float, y1: float, x2: float, y2: float, eps: float = 1e-3) -> bool:
    if abs(x1 - x2) < eps:
        return abs(px - x1) < eps and min(y1, y2) - eps <= py <= max(y1, y2) + eps
    if abs(y1 - y2) < eps:
        return abs(py - y1) < eps and min(x1, x2) - eps <= px <= max(x1, x2) + eps
    return False


def verify_erc(sch: Schematic) -> Dict[str, List[str]]:
    """
    Reconstruct electrical nets from exact sheet geometry (wires, junctions,
    labels, power symbols, pin endpoints) and validate circuit invariants.
    """
    parent: Dict[Tuple[float, float], Tuple[float, float]] = {}

    def find(p: Tuple[float, float]) -> Tuple[float, float]:
        parent.setdefault(p, p)
        while parent[p] != p:
            parent[p] = parent[parent[p]]
            p = parent[p]
        return p

    def union(a: Tuple[float, float], b: Tuple[float, float]) -> None:
        ra, rb = find(a), find(b)
        if ra != rb:
            parent[ra] = rb

    # 1. Wire endpoints
    for w in sch.wires:
        union((w.x1, w.y1), (w.x2, w.y2))

    # 2. Junctions connect to any wire passing through them
    for j in sch.junctions:
        jp = (j.x, j.y)
        find(jp)
        for w in sch.wires:
            if _pt_on_segment(j.x, j.y, w.x1, w.y1, w.x2, w.y2):
                union(jp, (w.x1, w.y1))

    # 3. Labels connect to wires/pins at their exact anchor AND globally by name
    label_anchors: Dict[str, List[Tuple[float, float]]] = {}
    for lb in sch.labels:
        lp = (lb.x, lb.y)
        find(lp)
        for w in sch.wires:
            if _pt_on_segment(lb.x, lb.y, w.x1, w.y1, w.x2, w.y2):
                union(lp, (w.x1, w.y1))
        label_anchors.setdefault(lb.name, []).append(lp)

    for pts in label_anchors.values():
        for p in pts[1:]:
            union(pts[0], p)

    # 4. Symbol pins (power symbols connect globally by rail name!)
    nc_set = {(nc.x, nc.y) for nc in sch.no_connects}
    power_anchors: Dict[str, List[Tuple[float, float]]] = {}
    pin_locations: List[Tuple[str, str, Tuple[float, float], bool]] = []

    for s in sch.symbols:
        ls = sch.lib[s.lib_id]
        for p in ls.pins:
            pt = local_to_sheet(p.x, p.y, s.x, s.y, s.rot)
            find(pt)
            # Connect pin if it lands on a wire endpoint or junction
            for w in sch.wires:
                if pt == (w.x1, w.y1) or pt == (w.x2, w.y2):
                    union(pt, (w.x1, w.y1))
            if ls.is_power and s.value != "PWR_FLAG":
                power_anchors.setdefault(s.value, []).append(pt)
            elif not ls.is_power:
                pin_locations.append((s.ref, p.number, pt, pt in nc_set))

    for pts in power_anchors.values():
        for p in pts[1:]:
            union(pts[0], p)

    # Name nets
    root_names: Dict[Tuple[float, float], List[str]] = {}
    for name, pts in power_anchors.items():
        root_names.setdefault(find(pts[0]), []).append(name)
    for name, pts in label_anchors.items():
        root_names.setdefault(find(pts[0]), []).append(name)

    # Check for shorted distinct named nets!
    errors: List[str] = []
    for root, names in root_names.items():
        uniq = sorted(set(names))
        if len(uniq) > 1:
            errors.append(f"SHORT CIRCUIT between named nets: {uniq}")

    # Collect net membership
    nets: Dict[str, List[str]] = {}
    root_to_name: Dict[Tuple[float, float], str] = {}
    auto_idx = 0
    for ref, pin, pt, is_nc in pin_locations:
        if is_nc:
            continue
        r = find(pt)
        if r not in root_to_name:
            if r in root_names:
                root_to_name[r] = root_names[r][0]
            else:
                auto_idx += 1
                root_to_name[r] = f"Net-({ref}-Pad{pin})"
        nets.setdefault(root_to_name[r], []).append(f"{ref}.{pin}")

    # Check single-pin floating nets
    for net, members in nets.items():
        if len(members) < 2:
            errors.append(f"FLOATING / UNCONNECTED PIN on net {net}: {members}")

    # Verify critical architectural assertions
    def assert_same_net(a: str, b: str, desc: str) -> None:
        na = next((k for k, v in nets.items() if a in v), None)
        nb = next((k for k, v in nets.items() if b in v), None)
        if na is None or na != nb:
            errors.append(f"ASSERTION FAILED ({desc}): {a} ({na}) != {b} ({nb})")

    assert_same_net("J1.1", "F1.1", "12V_IN -> Fuse")
    assert_same_net("F1.2", "D1.1", "Fused +12V -> TVS")
    assert_same_net("F1.2", "D2.2", "Fused +12V -> Reverse polarity diode Anode")
    assert_same_net("D2.1", "U2.1", "D2 Cathode -> L7805 IN")
    assert_same_net("U2.3", "D4.2", "L7805 OUT -> SS14 Anode")
    assert_same_net("D4.1", "U1.1", "SS14 Cathode (+5V_MCU) -> RP2040-Zero 5V")
    assert_same_net("U1.2", "U2.2", "RP2040-Zero GND -> L7805 GND")
    assert_same_net("U1.3", "C6.1", "RP2040-Zero 3V3 -> C6")

    for ch in (1, 2, 3):
        pwm_pin = {1: "U1.7", 2: "U1.6", 3: "U1.5"}[ch]
        enc_a_pin = {1: "U1.23", 2: "U1.19", 3: "U1.15"}[ch]
        enc_b_pin = {1: "U1.22", 2: "U1.18", 3: "U1.14"}[ch]
        enc_sw_pin = {1: "U1.21", 2: "U1.17", 3: "U1.13"}[ch]
        ext_sw_pin = {1: "U1.20", 2: "U1.16", 3: "U1.12"}[ch]

        assert_same_net(pwm_pin, f"R{ch}01.1", f"CH{ch} PWM -> NPN Base R_b")
        assert_same_net(pwm_pin, f"R{ch}02.1", f"CH{ch} PWM -> Boot-Safe R_pd")
        assert_same_net(f"R{ch}01.2", f"Q{ch}1.1", f"CH{ch} R_b -> MMBT4401 Base")
        assert_same_net(f"Q{ch}1.2", "U2.2", f"CH{ch} MMBT4401 Emitter -> GND")
        assert_same_net(f"Q{ch}1.3", f"R{ch}03.2", f"CH{ch} MMBT4401 Collector -> R_pu")
        assert_same_net(f"R{ch}03.1", "F1.2", f"CH{ch} R_pu -> +12V")
        assert_same_net(f"Q{ch}1.3", f"R{ch}04.1", f"CH{ch} MMBT4401 Collector -> R_g")
        assert_same_net(f"R{ch}04.2", f"Q{ch}2.1", f"CH{ch} R_g -> AOD21357 Gate")
        assert_same_net(f"Q{ch}2.3", "F1.2", f"CH{ch} AOD21357 Source -> +12V")
        assert_same_net(f"Q{ch}2.2", f"J{ch+4}.1", f"CH{ch} AOD21357 Drain -> Output Terminal+")
        assert_same_net(f"Q{ch}2.2", f"D{ch}01.1", f"CH{ch} AOD21357 Drain -> Flyback Cathode")
        assert_same_net(f"D{ch}01.2", "U2.2", f"CH{ch} Flyback Anode -> GND")
        assert_same_net(f"J{ch+4}.2", "U2.2", f"CH{ch} Output Terminal- -> GND")

        assert_same_net(enc_a_pin, f"R{ch}5.2", f"CH{ch} ENC_A -> MCU")
        assert_same_net(enc_b_pin, f"R{ch}6.2", f"CH{ch} ENC_B -> MCU")
        assert_same_net(enc_sw_pin, f"R{ch}7.2", f"CH{ch} ENC_SW -> MCU")
        assert_same_net(ext_sw_pin, f"R{ch}8.2", f"CH{ch} EXT_SW -> MCU")
        assert_same_net(f"SW{ch}.A", f"R{ch}5.1", f"CH{ch} Encoder A -> Filter")
        assert_same_net(f"SW{ch}.B", f"R{ch}6.1", f"CH{ch} Encoder B -> Filter")
        assert_same_net(f"SW{ch}.S1", f"R{ch}7.1", f"CH{ch} Encoder S1 -> Filter")
        assert_same_net(f"J{ch+1}.1", f"R{ch}8.1", f"CH{ch} Ext Switch -> Filter")

    if errors:
        raise RuntimeError("ERC FAILED:\n  " + "\n  ".join(errors))

    return nets


def export_bom_csv(sch: Schematic) -> str:
    groups: Dict[Tuple[str, str, str, str], List[str]] = {}
    for s in sch.symbols:
        ls = sch.lib[s.lib_id]
        if ls.is_power:
            continue
        key = (s.value, s.footprint, s.mpn, s.description)
        groups.setdefault(key, []).append(s.ref)

    def ref_sort_key(r: str) -> Tuple[str, int]:
        m = re.match(r"^([A-Za-z]+)(\d+)$", r)
        return (m.group(1), int(m.group(2))) if m else (r, 0)

    rows = ["Qty,Designators,Value,MPN,Package / Footprint,Description"]
    for (val, fp, mpn, desc), refs in sorted(groups.items(), key=lambda kv: ref_sort_key(sorted(kv[1], key=ref_sort_key)[0])):
        refs_sorted = sorted(refs, key=ref_sort_key)
        designators = " ".join(refs_sorted)
        rows.append(f'{len(refs_sorted)},"{designators}","{val}","{mpn}","{fp}","{desc}"')
    return "\n".join(rows) + "\n"


def main() -> None:
    repo = Path(__file__).resolve().parent.parent
    sch = build_light_controller_schematic()

    # 1. Run automated ERC verification
    nets = verify_erc(sch)
    print(f"ERC PASSED! Verified {len(nets)} electrical nets, {len(sch.symbols)} symbol instances, {len(sch.wires)} wires.")

    # 2. Write KiCad project & schematic
    (repo / "light-controller.kicad_pro").write_text(serialize_kicad_pro("light-controller"), encoding="utf-8")
    (repo / "light-controller.kicad_sch").write_text(serialize_kicad_sch(sch), encoding="utf-8")

    # 3. Write synchronized SVG schematic
    (repo / "schematic.svg").write_text(render_svg(sch), encoding="utf-8")

    # 4. Write BOM.csv directly from the schematic
    (repo / "BOM.csv").write_text(export_bom_csv(sch), encoding="utf-8")

    print("Generated:")
    for fname in ("light-controller.kicad_pro", "light-controller.kicad_sch", "schematic.svg", "BOM.csv"):
        p = repo / fname
        print(f"  - {p} ({p.stat().st_size:,} bytes)")


if __name__ == "__main__":
    main()
