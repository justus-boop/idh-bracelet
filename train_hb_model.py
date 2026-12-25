#!/usr/bin/env python3
"""Train/evaluate Hb regression from finger PPG (Abuzairi 2023 data), subject-level CV only.
Usage: python3 train_hb_model.py DATA_DIR [OUT_HEADER]
No age/gender features. Features computed on 125-sample windows (5 s at the dataset's
effective ~25 Hz). See printed results; export best model to hb_model.h."""
import sys, glob, os, datetime
import numpy as np, pandas as pd
from scipy.stats import skew, kurtosis
from sklearn.linear_model import Ridge
from sklearn.ensemble import GradientBoostingRegressor
from sklearn.neural_network import MLPRegressor
from sklearn.preprocessing import StandardScaler
from sklearn.pipeline import make_pipeline
from sklearn.model_selection import GroupKFold, GridSearchCV

FS = 25.0
W = 125          # window samples (5 s)
STRIDE = 25
DATA = sys.argv[1]
OUT = sys.argv[2] if len(sys.argv) > 2 else None

def feats_F1(r, i):
    return [r.mean(), skew(r), kurtosis(r), i.mean(), skew(i), kurtosis(i)]

def detrend(x):
    t = np.arange(len(x)) - (len(x) - 1) / 2.0
    b = (t * (x - x.mean())).sum() / (t * t).sum()
    return x - x.mean() - b * t

def feats_F2(r, i):
    dr, di = detrend(r), detrend(i)
    mr, mi = r.mean(), i.mean()
    acr, aci = dr.std(), di.std()           # population std (ddof=0), matches firmware
    ar, ai = acr / mr, aci / mi
    return [skew(dr), kurtosis(dr), skew(di), kurtosis(di), mr / mi, ar, ai, ar / ai]

F1N = ["mean_r","skew_r","kurt_r","mean_i","skew_i","kurt_i"]
F2N = ["skew_dr","kurt_dr","skew_di","kurt_di","mean_r/mean_i","acdc_r","acdc_i","R"]

rows = []
for s in range(1, 69):
    d = pd.read_csv(os.path.join(DATA, "raw_per_subject", f"{s}.csv"))
    r = d["Red (a.u)"].values.astype(float); i = d["Infra Red (a.u)"].values.astype(float)
    hb = float(d["Hemoglobin (g/dL)"].iloc[0])
    for k, o in enumerate(range(0, len(r) - W + 1, STRIDE)):
        rr, ii = r[o:o+W], i[o:o+W]
        rows.append((s, k, o, hb, feats_F1(rr, ii), feats_F2(rr, ii)))
G = np.array([x[0] for x in rows]); Y = np.array([x[3] for x in rows])
X1 = np.array([x[4] for x in rows]); X2 = np.array([x[5] for x in rows])
OFF = np.array([x[2] for x in rows])
subs = np.unique(G)
print(f"subjects={len(subs)} windows={len(rows)} W={W} samples ({W/FS:.1f} s at {FS} Hz assumed)")

def models():
    return {
      "mean": None,
      "ridge": (make_pipeline(StandardScaler(), Ridge()), {"ridge__alpha": [0.1,1,10,100,1000]}),
      "ols": (make_pipeline(StandardScaler(), Ridge()), {"ridge__alpha": [0.01]}),   # ~unregularised: shows how much window-to-window noise a model with real sensitivity would pass on
      "gbr": (GradientBoostingRegressor(n_estimators=100, max_depth=2, learning_rate=0.05, subsample=0.8, random_state=0), {"min_samples_leaf":[5,20]}),
      "mlp": (make_pipeline(StandardScaler(), MLPRegressor(hidden_layer_sizes=(8,), alpha=1.0, max_iter=400, random_state=0)), {"mlpregressor__alpha":[1,10]}),
    }

def fit_pred(name, Xtr, ytr, gtr, Xte, seed):
    if name == "mean":
        return np.full(len(Xte), ytr.mean())
    est, grid = models()[name]
    inner = GroupKFold(n_splits=5)
    gs = GridSearchCV(est, grid, cv=inner, scoring="neg_mean_absolute_error", n_jobs=-1)
    gs.fit(Xtr, ytr, groups=gtr)
    return gs.predict(Xte)

def cv(X, name, reps=10, folds=10):
    maes, rmses, r2s, wsd = [], [], [], []
    for rep in range(reps):
        rng = np.random.RandomState(rep)
        perm = rng.permutation(subs)
        fold_of = {s: k % folds for k, s in enumerate(perm)}
        f = np.array([fold_of[g] for g in G])
        pred = np.zeros(len(Y))
        for k in range(folds):
            te = f == k; tr = ~te
            pred[te] = fit_pred(name, X[tr], Y[tr], G[tr], X[te], rep)
        # subject-level: mean of window predictions per subject
        sp = np.array([pred[G == s].mean() for s in subs]); sy = np.array([Y[G == s][0] for s in subs])
        e = sp - sy
        maes.append(np.abs(e).mean()); rmses.append(np.sqrt((e**2).mean()))
        r2s.append(1 - (e**2).sum() / ((sy - sy.mean())**2).sum())
        # within-subject SD of window predictions (same true Hb)
        wsd.append(np.mean([pred[G == s].std(ddof=1) for s in subs]))
    return np.mean(maes), np.std(maes), np.mean(rmses), np.mean(r2s), np.mean(wsd)

results = {}
print("\nSubject-level 10-fold x10 repeats, inner 5-fold group CV for hyperparameters")
print(f"{'set':4s} {'model':6s} {'MAE':>6s} {'(sd)':>6s} {'RMSE':>6s} {'R2':>6s} {'withinSD':>9s}")
for setname, X in (("F1", X1), ("F2", X2)):
    for name in ("mean", "ridge", "ols", "gbr", "mlp"):
        if name == "mean" and setname == "F2": continue
        reps = int(os.environ.get("REPS", 10))
        if name == "mlp": reps = min(reps, int(os.environ.get("MLP_REPS", 3)))   # MLP is slow; fewer repeats
        res = cv(X, name, reps=reps)
        results[(setname, name)] = res
        print(f"{setname:4s} {name:6s} {res[0]:6.3f} {res[1]:6.3f} {res[2]:6.3f} {res[3]:6.3f} {res[4]:9.3f}", flush=True)

# Pick: lowest MAE among exportable (ridge only is cheaply exportable; gbr/mlp also but keep ridge for firmware simplicity unless clearly better)
base = results[("F1", "mean")][0]
cands = {k: v for k, v in results.items() if k[1] in ("ridge",)}
best = min(cands, key=lambda k: cands[k][0])
# Prefer F2 (less dependent on absolute light level / sensor settings) when it is within 0.02 g/dL of the best.
if ("F2", "ridge") in cands and cands[("F2", "ridge")][0] <= cands[best][0] + 0.02:
    best = ("F2", "ridge")
print(f"\nmean baseline MAE={base:.3f}; best exportable (ridge) = {best} MAE={cands[best][0]:.3f}")
if cands[best][0] >= base - 0.02:
    print("NOTE: best model is NOT meaningfully better than predicting the training mean.")

# Final fit on all subjects
Xb = X2 if best[0] == "F2" else X1
sc = StandardScaler().fit(Xb)
gs = GridSearchCV(Ridge(), {"alpha":[0.1,1,10,100,1000]}, cv=GroupKFold(5), scoring="neg_mean_absolute_error")
gs.fit(sc.transform(Xb), Y, groups=G)
rg = gs.best_estimator_
print("final ridge alpha", rg.alpha, "coef", np.round(rg.coef_, 3), "intercept", round(rg.intercept_, 3))

# test vectors: 5 traces, first window + a later window
tv = []
for s in (1, 7, 20, 40, 60):
    for o in (0, 100):
        idx = np.where((G == s) & (OFF == o))[0][0]
        x = (X2 if best[0]=="F2" else X1)[idx]
        tv.append((s, o, x, float(rg.predict(sc.transform(x[None]))[0])))

if OUT:
    names = F2N if best[0] == "F2" else F1N
    r = cands[best]
    with open(OUT, "w") as f:
        f.write("#pragma once\n// Auto-generated by train_hb_model.py - do not edit by hand.\n")
        f.write(f"// Trained {datetime.date.today()} on Abuzairi 2023 (Mendeley xdrwrh9zbk), {len(subs)} subjects, {len(rows)} windows.\n")
        f.write("// Subject-level 10-fold CV x10, no age/gender. CV results (g/dL):\n")
        f.write(f"//   mean baseline MAE {base:.3f}; this model ({best[0]} ridge) MAE {r[0]:.3f} RMSE {r[2]:.3f} R2 {r[3]:.3f}\n")
        f.write(f"//   within-subject SD of window predictions {r[4]:.3f} g/dL\n")
        if r[0] >= base - 0.02:
            f.write("// WARNING: this model is no better than predicting a constant on the Abuzairi data.\n")
        f.write("#define HB_MODEL_NAME \"%s ridge\"\n" % best[0])
        f.write("#define HB_MODEL_FEATURE_SET %d\n" % (2 if best[0]=="F2" else 1))
        f.write("#define HB_MODEL_CV_MAE %.3ff\n" % r[0])
        f.write("#define HB_MODEL_BASELINE_MAE %.3ff\n" % base)
        f.write("#define HB_MODEL_WITHIN_SD %.3ff\n" % r[4])
        f.write("#define HB_FS_HZ %.1ff\n#define HB_WINDOW_SAMPLES %d\n" % (FS, W))
        f.write("#define HB_NFEAT %d\n" % len(names))
        f.write("// feature order: " + ", ".join(names) + "\n")
        f.write("static const float HB_SCALER_MEAN[HB_NFEAT] = {" + ", ".join("%.9g" % v for v in sc.mean_) + "};\n")
        f.write("static const float HB_SCALER_SD[HB_NFEAT] = {" + ", ".join("%.9g" % v for v in sc.scale_) + "};\n")
        f.write("static const float HB_COEF[HB_NFEAT] = {" + ", ".join("%.9g" % v for v in rg.coef_) + "};\n")
        f.write("static const float HB_INTERCEPT = %.9gf;\n" % rg.intercept_)
    with open(os.path.join(os.path.dirname(OUT) or ".", "hb_testvectors.csv"), "w") as f:
        f.write("subject,offset,hb_python\n")
        for s, o, x, p in tv: f.write(f"{s},{o},{p:.6f}\n")
    print("wrote", OUT)
