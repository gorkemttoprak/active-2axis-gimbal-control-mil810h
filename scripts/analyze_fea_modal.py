"""Optional CSV integrity check. The MATLAB runner performs modal comparison."""
import csv
import math
import re
from pathlib import Path


def read_modes(path):
    values = {}
    with path.open(encoding="utf-8-sig", newline="") as stream:
        rows = csv.DictReader(stream)
        if (rows.fieldnames or [])[:2] != ["parca_veya_mod", "frekans_hz"]:
            raise ValueError("Unexpected FEA header")
        for row in rows:
            match = re.match(r"^mod[_ ]*([123])(?:$|[_ ])", row["parca_veya_mod"].strip(), re.I)
            if match:
                index = int(match.group(1))
                value = float(row["frekans_hz"])
                if index in values or not math.isfinite(value) or value < 0:
                    raise ValueError("Duplicate mode or invalid frequency")
                values[index] = value
    return values


if __name__ == "__main__":
    modes = read_modes(Path(__file__).resolve().parents[1] / "cad_imports/solid_fea_ozet.csv")
    if len(modes) == 3 and all(modes.values()):
        print("COMPARISON_ONLY", [modes[i] for i in (1, 2, 3)], "Hz")
    else:
        print("PENDING (three positive labelled frequencies required)")
