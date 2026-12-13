#!/usr/bin/env python3
"""Prepare a log for PlotJuggler: no comment or end lines, time in seconds in column `t`.

    scripts/log2plot.py                      # the newest logs/flight_NN.csv
    scripts/log2plot.py logs/flight_29.csv [more files]

Works on flight logs (`l` and SD card), identification (`k`) and raw captures (`g`). Writes
logs/plot/<same name>.csv and <same name>.xml (the layout scripts/plotjuggler.xml, pointed at that
file) and prints the command that opens them. Standard library only.
"""
import argparse
import pathlib
import re
import sys
import xml.etree.ElementTree as ET

ROOT = pathlib.Path(__file__).resolve().parent.parent


def export(path, out_dir):
    header, rows = None, []
    with open(path) as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith("#") or line.endswith(" end"):
                continue
            p = line.split(",")
            if header is None:
                if p[0] not in ("F", "I", "R"):
                    continue                            # console noise above the log
                header = p
            elif p[0] == header[0] and len(p) == len(header):
                rows.append(p)
    if header is None or not rows:
        sys.exit(f"{path}: no log rows")
    # second column: ms since the start, or the sample number at 1 kHz (raw capture)
    if header[1] not in ("ms", "i"):
        sys.exit(f"{path}: unknown time column {header[1]!r}")
    out_dir.mkdir(parents=True, exist_ok=True)
    out = out_dir / (path.stem + ".csv")
    with open(out, "w") as f:
        f.write("t," + ",".join(header[2:]) + "\n")
        for p in rows:
            f.write(f"{int(p[1]) / 1000:.3f}," + ",".join(p[2:]) + "\n")
    return out


def layout_for(csv):
    """A layout for one log: curves the log lacks are left out (older logs have fewer columns), and the
    data file is named in it, because PlotJuggler takes the CSV settings (time column t) without
    asking only then."""
    with open(csv) as f:
        columns = set(f.readline().strip().split(","))
    root = ET.parse(ROOT / "scripts" / "plotjuggler.xml").getroot()
    window = root.find("tabbed_widget")
    for tab in window.findall("Tab"):
        split = tab.find("Container/DockSplitter")
        for area in split.findall("DockArea"):
            plot = area.find("plot")
            for curve in plot.findall("curve"):
                if curve.get("name") not in columns:
                    plot.remove(curve)
            if not plot.findall("curve"):
                split.remove(area)
        n = len(split)
        if n:
            split.set("count", str(n))
            split.set("sizes", ";".join([f"{1 / n:.4f}"] * n))
        else:
            window.remove(tab)
    fi = ET.SubElement(ET.SubElement(root, "previouslyLoaded_Datafiles"), "fileInfo",
                       filename=csv.name, prefix="")
    ET.SubElement(ET.SubElement(fi, "plugin", ID="DataLoad CSV"), "parameters",
                  time_axis="t", delimiter="0", skip_rows="0")
    out = csv.with_suffix(".xml")
    ET.ElementTree(root).write(out, encoding="UTF-8", xml_declaration=True)
    return out


def newest():
    logs = [(int(m[1]), p) for p in (ROOT / "logs").glob("flight_*.csv")
            if (m := re.fullmatch(r"flight_(\d+)\.csv", p.name))]
    if not logs:
        sys.exit("no logs/flight_NN.csv")
    return max(logs)[1]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("files", nargs="*", type=pathlib.Path)
    ap.add_argument("-o", "--out", type=pathlib.Path, default=ROOT / "logs" / "plot", help="output folder")
    args = ap.parse_args()
    for path in args.files or [newest()]:
        out = export(path, args.out)
        print(f"{out}\n  ros2 run plotjuggler plotjuggler -l {layout_for(out)}")


if __name__ == "__main__":
    main()
