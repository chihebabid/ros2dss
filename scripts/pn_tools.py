#!/usr/bin/env python3
"""
Convert modular Petri nets between the DSS-Checker format and the ros2dss format.

DSS-Checker (one file for the whole modular net):
    Module : N
    Places ... End  Transitions ... End  Input ... End  Output ... End      (once per module)
    Sync ... End                                                           (all the fusion sets)

ros2dss (one file per module, given to one ROS 2 node):
    Total : N
    Module : k                                                             (1-based)
    Places ... End  Transitions ... End  Input ... End  Output ... End
    Sync ... End                                                           (sync transitions of the module)

Usage:
    pn_tools.py split  model.pn  output_dir     # DSS-Checker -> ros2dss (output_dir/model_1.pn, ...)
    pn_tools.py merge  output.pn module_1.pn module_2.pn ...   # ros2dss -> DSS-Checker
"""
import os
import re
import sys

SEPARATORS = re.compile(r"[\s,;():]+")


def tokens(text):
    return [t for t in SEPARATORS.split(text) if t]


def read_sections(words, pos, names):
    """Read the sections names (each one "Name ... End") from words[pos:], return (dict, new pos)."""
    sections = {}
    for name in names:
        if words[pos] != name:
            raise ValueError(f"expected section {name}, found {words[pos]}")
        pos += 1
        content = []
        while words[pos] != "End":
            content.append(words[pos])
            pos += 1
        sections[name] = content
        pos += 1
    return sections, pos


def transitions_of(module):
    return [t for t in module["Transitions"] if t != "End"]


def format_module(module):
    """Text of the sections Places, Transitions, Input and Output of a module."""
    out = ["Places"]
    marking = None
    places = module["Places"]
    i = 0
    while i < len(places):
        if places[i] == "Marquage":
            out.append(f"    Marquage : {places[i + 1]};")
            i += 2
            names = []
            while i < len(places) and places[i] != "Marquage":
                names.append(places[i])
                i += 1
            if names:
                out.append("    " + ", ".join(names))
        else:
            i += 1
    out.append("End")
    out.append("Transitions")
    out.append("    " + ", ".join(transitions_of(module)))
    out.append("End")
    for section in ("Input", "Output"):
        out.append(section)
        items = module[section]
        i = 0
        while i < len(items):
            transition = items[i]
            i += 1
            arc = []
            while items[i] != "]":
                arc.append(items[i])
                i += 1
            arc.append(items[i])
            i += 1
            out.append(f"    {transition} " + " ".join(arc))
        out.append("End")
    return "\n".join(out)


def split(model, output_dir):
    with open(model) as f:
        words = tokens(f.read())
    if words[0] != "Module":
        raise ValueError("not a DSS-Checker model: it must start with 'Module : N'")
    count = int(words[1])
    pos = 2
    modules = []
    for _ in range(count):
        module, pos = read_sections(words, pos, ["Places", "Transitions", "Input", "Output"])
        modules.append(module)
    sync, pos = read_sections(words, pos, ["Sync"])
    sync = set(sync["Sync"])
    os.makedirs(output_dir, exist_ok=True)
    base = os.path.splitext(os.path.basename(model))[0]
    files = []
    for index, module in enumerate(modules, start=1):
        module_sync = [t for t in transitions_of(module) if t in sync]
        path = os.path.join(output_dir, f"{base}_{index}.pn")
        with open(path, "w") as f:
            f.write(f"Total : {count}\nModule : {index}\n\n")
            f.write(format_module(module))
            f.write("\n\nSync\n    " + ", ".join(module_sync) + "\nEnd\n")
        files.append(path)
    print(",".join(files))


def merge(output, inputs):
    modules = {}
    sync = []
    total = None
    for path in inputs:
        with open(path) as f:
            words = tokens(f.read())
        if words[0] != "Total" or words[2] != "Module":
            raise ValueError(f"{path}: not a ros2dss model (Total : N / Module : k expected)")
        total = int(words[1])
        index = int(words[3])
        module, _ = read_sections(words, 4, ["Places", "Transitions", "Input", "Output", "Sync"])
        modules[index] = module
        for t in module["Sync"]:
            if t not in sync:
                sync.append(t)
    if sorted(modules) != list(range(1, total + 1)):
        raise ValueError(f"expected modules 1..{total}, got {sorted(modules)}")
    with open(output, "w") as f:
        f.write(f"Module : {total}\n")
        for index in range(1, total + 1):
            f.write(format_module(modules[index]) + "\n")
        f.write("Sync\n    " + ", ".join(sync) + "\nEnd\n")
    print(output)


if __name__ == "__main__":
    if len(sys.argv) >= 4 and sys.argv[1] == "split":
        split(sys.argv[2], sys.argv[3])
    elif len(sys.argv) >= 4 and sys.argv[1] == "merge":
        merge(sys.argv[2], sys.argv[3:])
    else:
        print(__doc__)
        sys.exit(1)
