"""Read-only consistency checks for the public WG Dual FOC R5 hardware folder.

Python 3.9+, standard library. No upload, hardware access or file extraction.
These checks cannot validate the electrical or thermal behaviour of a board.
"""
import csv
import hashlib
import json
from pathlib import Path, PurePosixPath
from zipfile import ZipFile

BASE = Path(__file__).resolve().parent


def require(condition, description):
    if not condition:
        raise SystemExit("FAIL: " + description)


def digest(data):
    return hashlib.sha256(data).hexdigest()


def read_json(path):
    return json.loads((BASE / path).read_text(encoding="utf-8-sig"))


def table(path):
    with (BASE / path).open(encoding="utf-8-sig", newline="") as stream:
        return list(csv.DictReader(stream))


def unique(values, count, label):
    items = list(values)
    result = set(items)
    require(len(items) == len(result) == count and "" not in result, label)
    return result


def integrity():
    manifest = (BASE / "SHA256SUMS.txt").read_text(encoding="utf-8")
    seen = set()
    for line in manifest.splitlines():
        sha, name = line.split("  ", 1)
        path = BASE / name
        require(name not in seen and "\\" not in name and ":" not in name
                and ".." not in PurePosixPath(name).parts
                and not PurePosixPath(name).is_absolute()
                and BASE in path.resolve().parents, "unexpected path: " + name)
        require(path.is_file() and digest(path.read_bytes()) == sha, name)
        seen.add(name)
    require("verify_release.py" in seen and "README.md" in seen, "incomplete list")
    print(f"PASS  {len(seen)} listed SHA-256 digests")


def project():
    native = read_json("06_Checks/EDA_Reopen.json")
    archive = BASE / "01_EDA/WG-Dual-R5-JLCEDA.zip"
    require(digest(archive.read_bytes()) == native["sha256"], "project digest")
    members = native["source_files"]
    require(len(members) == 16 and "WG-Dual.eprj3" in members and
            "pcb/WG-Dual.epcb2" in members and
            sum(n.endswith(".esch2") for n in members) == 12, "native files")
    with ZipFile(archive) as z:
        prefix = "WG-Dual-R5-JLCEDA/"
        require(sorted(z.namelist()) == sorted(prefix+n for n in members), "project ZIP")
        for name, expected in members.items():
            data = z.read(prefix + name)
            require(digest(data) == expected and
                    data == (BASE / "01_EDA" / name).read_bytes(), name)
    require(not native["erc"] and not native["drc"] and native["board"]["pass"]
            and native["detail"]["totalCount"] == native["rats"]["total"] == 0
            and len(native["sheets"]) == 12 and all(item["strict"] and
            not item["findings"] for item in native["sheets"]), "EDA report")
    print("PASS  Project ZIP, 16 JLCEDA files and recorded ERC/DRC results")


def manufacturing():
    archive = BASE / "03_CAM/WG-Dual-R5_Gerber.zip"
    cam = read_json("06_Checks/CAM_Release.json")
    other = read_json("06_Checks/Other_Parser.json")
    require(digest(archive.read_bytes()) == other["sha256"], "Gerber digest")
    with ZipFile(archive) as z:
        types = sorted(PurePosixPath(i).suffix for i in z.namelist())
        expected = ".GTL .G1 .G2 .GBL .GTO .GBO .GTS .GBS .GTP .GKO .DRL .DRL"
        require(types == sorted(expected.split()) and z.testzip() is None, "Gerber layers")
    require(not cam["errors"] and not other["opens"] and not other["shorts"]
            and cam["pads"] == 806 and cam["signal_nets"] == other["signal_nets"] == 160
            and cam["isolated_copper_groups"] == other["isolated"] == 0, "CAM report")
    require(len(table("07_Source/Manual_routes.csv")) ==
            sum(cam["track_segments_by_layer"].values()) == 1676, "tracks")
    require(len(table("07_Source/Via_map.csv")) == cam["vias"] == 556, "vias")
    print("PASS  Gerber ZIP, recorded CAM results, 1,676 segments and 556 vias")


def placements():
    refs = {}
    rows = {}
    for group, cpl, skus, count in (
        ("PCBA", "PCBA_CPL", 54, 217), ("SMT", "SMT_CPL_Library", 49, 197)
    ):
        bom = table("04_BOM/" + group + "_BOM.csv")
        coords = table("04_BOM/" + cpl + ".csv")
        require(len(bom) == skus, group + " row count")
        ids = unique((ref.strip() for row in bom for ref in row["Designator"].split(",")),
                     count, group + " BOM designators")
        require(ids == unique((row["Designator"] for row in coords), count, cpl),
                group + " placements")
        refs[group] = ids
        rows[group] = {row["Designator"]: row for row in coords}
        require(not ids.intersection({"R80", "R81", "R82"}) and
                any("U6" in r["Designator"].split(",") and
                    r["LCSC Part #"] == "C9900061489" for r in bom), "U6 assembly")
    tht = unique((row["位号"] for row in table("04_BOM/THT_Assembly.csv")), 20, "THT")
    require(not refs["SMT"].intersection(tht) and refs["SMT"] | tht == refs["PCBA"],
            "SMT / THT partition")
    require(all(rows["PCBA"][k] == r for k, r in rows["SMT"].items()), "SMT coordinates")
    require(len(table("05_WG_FOC/U1_Pinout.csv")) == 64, "MCU pins")
    print("PASS  217 mounted parts, 197 SMT + 20 THT, paired BOM/CPL and MCU map")


if __name__ == "__main__":
    integrity()
    project()
    manufacturing()
    placements()
    print("Digital records only. No hardware test or production approval implied.")
