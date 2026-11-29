"""Regenerate docs/parts_list.md from docs/parts_cost.csv (prices) and cad/bom.csv (printed-part masses).
Run: python docs/make_parts_list.py"""
import csv
from collections import defaultdict
from pathlib import Path

D = Path(__file__).resolve().parent
PRINTED = [("motor_mount", "ASA / PETG-CF"), ("clamp_collar", "ASA / PETG-CF"), ("outer_ring", "PETG"), ("gimbal_frame", "PETG"),
           ("servo_mount", "PETG"), ("avionics_sled", "PETG"), ("bulkhead", "PETG"), ("pusher", "PETG"), ("nose_cone", "PETG")]

rows = list(csv.DictReader(open(D / "parts_cost.csv")))
grp = defaultdict(float)
for x in rows:
    grp[x["group"]] += float(x["price_cad"])
tot = sum(grp.values())
skip = sum(float(x["price_cad"]) for x in rows if x["item"] in ("Charger", "ASA filament"))
motor = float(next(x["price_cad"] for x in rows if x["item"] == "Motor"))
L = ["# Parts list and total cost", "",
     "Prices are in **Canadian dollars**, converted from typical US retail prices (late 2026) at 1 USD ≈ 1.42 CAD",
     "(mid-November 2026), for the pack size shown. Canadian store prices and shipping vary, so shop around; many items",
     "come cheaper in multi-packs you'll use again. The machine-readable list is [`parts_cost.csv`](parts_cost.csv). The",
     "CAD bill of materials, with every modelled part's mass and dimensions, is [`cad/bom.csv`](../cad/bom.csv).", "",
     "## What to buy", "",
     "| Group | Item | What to buy | Used | Pack | Price (CAD) | Notes |", "|---|---|---|---|---|---|---|"]
for x in rows:
    L.append(f"| {x['group']} | {x['item']} | {x['what to buy']} | {x['qty_used']} | {x['pack']} | {float(x['price_cad']):.2f} | {x['notes']} |")
L += ["", "## Total cost", "", "| Group | Cost (CAD) |", "|---|---|"]
L += [f"| {k} | {v:.2f} |" for k, v in grp.items()]
L += [f"| **Total** | **{tot:.2f}** |", "",
      f"- **≈ CA${tot:.0f} for everything**, including one G8ST-P motor, a LiPo charger and a spool each of PETG and ASA.",
      f"- **≈ CA${tot - skip:.0f}** if you already have a 2S charger and print the heat-side parts in PETG with the foil heat shield.",
      f"- **Each extra flight costs ≈ CA${motor:.0f}** for a new G8ST-P (it is single-use), plus a little Kevlar thread.",
      "- Not included: tools (soldering iron, drill bits, files), a launch controller, NAR or Tripoli membership and the",
      "  Level 1 certification ([safety.md](safety.md)). The motor comes with its igniter; check the box.", "",
      "## Printed parts (filament only)", "", "| Part | Material | Mass, solid | STL |", "|---|---|---|---|"]
bom = {x["part"]: x for x in csv.DictReader(open(D.parent / "cad" / "bom.csv"))}
pm = 0.0
for p, m in PRINTED:
    g = float(bom[p]["mass_each_g"]); pm += g
    L.append(f"| {p} | {m} | {g:.1f} g | [`cad/stl/{p}.stl`](../cad/stl/{p}.stl) |")
L += [f"| **Total** | | **{pm:.0f} g** (≈ {0.7 * pm:.0f} g as printed) | |", ""]
(D / "parts_list.md").write_text("\n".join(L) + "\n")
print(f"total CA${tot:.2f}, printed {pm:.0f} g")
