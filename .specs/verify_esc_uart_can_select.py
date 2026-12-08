#!/usr/bin/env python3
"""Check the before/after EasyEDA JLCEDA JSON netlists and all selector populations."""

import argparse
import itertools
import json
from pathlib import Path


PROJECT = "3d32b90762914481af029dc84cc3f26a"
SELECTORS = {
    "R52": ("ESC_PORT_1", "ESC_RX_5V"),
    "R53": ("ESC_PORT_2", "ESC_TX_5V"),
    "R54": ("ESC_PORT_1", "CAN1_H"),
    "R55": ("ESC_PORT_2", "CAN1_L"),
}
VARIANTS = {frozenset(("R52", "R53")): "UART", frozenset(("R54", "R55")): "CAN1"}


def require(condition, message):
    if not condition:
        raise SystemExit(message)


def pins(component):
    return {number: pin["net"] for number, pin in component["pinInfoMap"].items()}


def check(before, after):
    require(before["projectId"] == after["projectId"] == PROJECT, "Wrong project")
    old, new = before["components"], after["components"]
    require(old.keys() <= new.keys(), "Existing components missing")
    by_ref = {component["props"]["Designator"]: component for component in new.values()}
    require(len(by_ref) == len(new), "Duplicate designators")
    added = {new[key]["props"]["Designator"] for key in new.keys() - old.keys()}
    require(added == SELECTORS.keys(), f"Unexpected component additions: {added}")

    changed = set()
    for key, expected in old.items():
        ref = expected["props"]["Designator"]
        if ref in ("J4", "J5", "J6"):
            expected = json.loads(json.dumps(expected))
            for number, uart_net in (("1", "ESC_RX_5V"), ("2", "ESC_TX_5V")):
                require(expected["pinInfoMap"][number]["net"] == uart_net, f"Wrong baseline {ref}.{number}")
                expected["pinInfoMap"][number]["net"] = f"ESC_PORT_{number}"
                changed.add((ref, number))
            require(all(pins(new[key])[number] == "GND" for number in ("3", "4", "5")), f"Wrong {ref} ground")
        require(new[key] == expected, f"Unexpected native netlist change: {ref}")
    require(len(changed) == 6 and len(pins(by_ref["U1"])) == 100, "Incomplete pin coverage")
    for ref, nets in SELECTORS.items():
        component = by_ref[ref]
        props = component["props"]
        require(pins(component) == dict(zip(("1", "2"), nets)), f"Wrong {ref} pin mapping")
        require(props["Value"] == "0Ω" and props["Supplier Part"] == "C21189", f"Wrong {ref} part")
        require(props["Add into BOM"] == props["Convert to PCB"] == "yes", f"Missing {ref} in PCB/BOM")

    # Only fitted zero-ohm parts collapse nets. Nonzero bias and termination remain components.
    zero_ohm = {ref for ref, component in by_ref.items() if component["props"].get("Value") == "0Ω"}
    require(zero_ohm == SELECTORS.keys(), f"Unmodeled zero-ohm parts: {zero_ohm - SELECTORS.keys()}")
    states = []
    accepted = []
    for flags in itertools.product((False, True), repeat=len(SELECTORS)):
        fitted = frozenset(ref for ref, flag in zip(SELECTORS, flags) if flag)
        nets = {net for component in by_ref.values() for net in pins(component).values() if net}
        groups = {net: {net} for net in nets}
        for ref in fitted:
            port, branch = pins(by_ref[ref]).values()
            joined = groups[port] | groups[branch]
            for net in joined:
                groups[net] = joined
        first, second = groups["ESC_PORT_1"], groups["ESC_PORT_2"]
        mode = None
        if (first, second) == ({"ESC_PORT_1", "ESC_RX_5V"}, {"ESC_PORT_2", "ESC_TX_5V"}):
            mode = "UART"
        if (first, second) == ({"ESC_PORT_1", "CAN1_H"}, {"ESC_PORT_2", "CAN1_L"}):
            mode = "CAN1"
        require(mode == VARIANTS.get(fitted), f"Unexpected population outcome: {sorted(fitted)}")
        if mode:
            require(groups["GND"] == {"GND"} and groups["CAN1_H"].isdisjoint(groups["CAN1_L"]), "Direct short")
            accepted.append(mode)
        states.append(dict(fitted=sorted(fitted), mode=mode or "REJECT", port1=sorted(first), port2=sorted(second)))
    require(sorted(accepted) == ["CAN1", "UART"], "Missing accepted variant")
    return dict(before_parts=len(old), after_parts=len(new), changed_pins=sorted(changed), states=states)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("before", type=Path)
    parser.add_argument("after", type=Path)
    args = parser.parse_args()
    print(json.dumps(check(json.loads(args.before.read_text()), json.loads(args.after.read_text())), indent=2))
