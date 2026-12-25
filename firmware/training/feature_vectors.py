#!/usr/bin/env python3
"""Dump Python feature vectors for host unit test of the C++ features: python3 feature_vectors.py DATA_DIR OUT.csv
Re-uses the feature functions from train_hb_model.py (everything before 'rows = []')."""
import sys, os
src = open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "train_hb_model.py")).read()
head = src.split("rows = []")[0].replace("DATA = sys.argv[1]", "DATA = sys.argv[1]").replace("OUT = sys.argv[2] if len(sys.argv) > 2 else None", "OUT=None")
exec(head)
OUTF = sys.argv[2]
with open(OUTF, "w") as f:
    f.write("subject,offset," + ",".join(F1N) + "," + ",".join(F2N) + "\n")
    for s in (1, 7, 20, 40, 60):
        d = pd.read_csv(os.path.join(DATA, "raw_per_subject", f"{s}.csv"))
        r = d["Red (a.u)"].values.astype(float); i = d["Infra Red (a.u)"].values.astype(float)
        for o in (0, 100):
            v = feats_F1(r[o:o+W], i[o:o+W]) + feats_F2(r[o:o+W], i[o:o+W])
            f.write(f"{s},{o}," + ",".join("%.9g" % x for x in v) + "\n")
