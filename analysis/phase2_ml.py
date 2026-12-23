"""
Phase 2 - Helmet Impact ML
==========================
Can the sensor on the OUTSIDE of the helmet tell us what the HEAD inside felt?

    python analysis/phase2_ml.py                  # the new drops (both sensors 200 g)
    python analysis/phase2_ml.py --data old       # the first 115 drops (16 g inside sensor + gyroscope)
    python analysis/phase2_ml.py --data all       # both together
    python analysis/phase2_ml.py --threshold 20   # change the "check this player" g level

What it does, step by step:
  1. Reads every drop listed in the drop log.
  2. Measures features of the EXTERNAL impact waveform only (peak, duration, impulse, jerk...).
  3. Trains models to predict two things about the HEAD (internal sensor):
        a) peak g-force
        b) peak rotation speed (deg/s) - old drops only, the new inside sensor has no gyroscope
  4. Tests every model fairly with K-fold cross-validation (each drop is predicted by a
     model that never saw it), and compares against simply trusting the external reading.
  5. Saves poster charts, tables and the trained models in analysis/results_200g/
     (old drops: analysis/results/, both: analysis/results_all/).

Only drops without clipping or data gaps at the impact are used (see "Which drops are used").
"""

import argparse
import sys
import warnings
from pathlib import Path

import joblib
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
from sklearn.ensemble import RandomForestRegressor
from sklearn.linear_model import LinearRegression, RidgeCV
from sklearn.metrics import mean_squared_error, r2_score
from sklearn.model_selection import KFold, LeaveOneGroupOut, RepeatedKFold, cross_val_predict
from sklearn.pipeline import make_pipeline
from sklearn.preprocessing import StandardScaler

warnings.filterwarnings("ignore", category=UserWarning)

PROJECT = Path(__file__).resolve().parent.parent
OLD, NEW = PROJECT / "data", PROJECT / "data" / "200g"
# --data choice -> (folders holding drop_log.csv and drops/, where results go)
DATASETS = {
    "new": ([NEW], PROJECT / "analysis" / "results_200g"),
    "old": ([OLD], PROJECT / "analysis" / "results"),
    "all": ([OLD, NEW], PROJECT / "analysis" / "results_all"),
}
MIN_DROPS = 10           # 5-fold testing needs at least 2 drops in every fold

IMPACT_MS = 500          # the logger keeps 500 ms before the impact trigger
SEED = 42
ZONES = ["front", "left", "right", "rear", "top"]
SIDELINE_THRESHOLD_G = 10.0   # demo "check this player" threshold on HEAD g (or use --threshold)

# ---- chart style (validated palette; text stays in neutral inks) ----
BLUE, ORANGE, AQUA = "#257de0", "#f47230", "#00b894"
LIGHT_BLUE, DARK_BLUE = "#84b9f3", "#0f4a96"   # low drop -> high drop
INK, INK2, GRID, AXIS = "#191919", "#666666", "#e7e7e7", "#c2c2c2"
plt.rcParams.update({
    "font.family": ["Segoe UI", "DejaVu Sans"],
    "font.size": 11, "axes.titlesize": 13, "axes.titleweight": "bold",
    "axes.edgecolor": AXIS, "axes.labelcolor": INK2, "xtick.color": INK2, "ytick.color": INK2,
    "text.color": INK, "axes.grid": True, "grid.color": GRID, "grid.linewidth": 0.8,
    "axes.axisbelow": True, "axes.spines.top": False, "axes.spines.right": False,
    "legend.frameon": False, "figure.dpi": 150, "savefig.dpi": 200, "savefig.bbox": "tight",
})


# =========================================================================
# 1. Feature extraction - EXTERNAL sensor only
# =========================================================================
FEATURES = [
    "ext_peak_g",          # biggest total g on the shell
    "ext_fwd_peak_g",      # biggest g along each helmet direction (tells the model WHERE it hit)
    "ext_left_peak_g",
    "ext_up_peak_g",
    "ext_duration_ms",     # how long the impact pulse lasted
    "ext_rise_ms",         # time from start of the pulse to its peak
    "ext_impulse_g_ms",    # area under the pulse (g x ms) - the total "push" of the hit
    "ext_jerk_g_per_ms",   # fastest rate the g-force climbed - how sharp the hit was
    "ext_rebound_g",       # biggest bounce after the main hit
]
# Note: "free-fall time" was tried and removed - the drops were hand-guided, so the sensor
# never reached true free fall (0 g) and that measurement was meaningless.


def extract_features(df):
    """df = one drop file. Returns a dict of external-waveform features (or None if unusable)."""
    e = df.dropna(subset=["ext_mag_g"])
    t = e["timestamp_ms"].to_numpy(float)
    mag = e["ext_mag_g"].to_numpy(float)
    fwd, left, up = (e[c].to_numpy(float) for c in ("ext_fwd_g", "ext_left_g", "ext_up_g"))

    region = (t >= IMPACT_MS - 30) & (t <= IMPACT_MS + 100)
    if region.sum() < 50:
        return None
    idx = np.where(region)[0]
    p = idx[np.argmax(mag[idx])]
    peak = mag[p]

    # Pulse = the stretch around the peak where g stays above a threshold.
    thr = max(2.0, 0.1 * peak)
    s = p
    while s > 0 and mag[s - 1] >= thr:
        s -= 1
    f = p
    while f < len(mag) - 1 and mag[f + 1] >= thr:
        f += 1
    pulse = slice(s, f + 1)

    jerk = np.diff(mag[s:p + 1]) / np.maximum(np.diff(t[s:p + 1]), 1) if p > s else np.array([0.0])

    after = (t > t[f]) & (t <= t[f] + 150)
    rebound = mag[after].max() if after.any() else 1.0

    # Free fall: before the pulse, the sensor reads close to 0 g. Count how long.
    i = s - 1
    steps = 0
    while i >= 0 and mag[i] >= 0.5 and steps < 15:   # skip the very start of the pulse
        i -= 1
        steps += 1
    ff_end = t[i] if i >= 0 else t[0]
    while i >= 0 and mag[i] < 0.5:
        i -= 1
    ff_start = t[i + 1] if i + 1 < len(t) else ff_end

    return {
        "ext_peak_g": peak,
        "ext_fwd_peak_g": np.abs(fwd[idx]).max(),
        "ext_left_peak_g": np.abs(left[idx]).max(),
        "ext_up_peak_g": np.abs(up[idx]).max(),
        "ext_duration_ms": t[f] - t[s] + 1,
        "ext_rise_ms": t[p] - t[s],
        "ext_impulse_g_ms": float(np.trapezoid(mag[pulse], t[pulse])) if f > s else peak,
        "ext_jerk_g_per_ms": float(jerk.max()),
        "ext_rebound_g": rebound,
        "ext_freefall_ms": ff_end - ff_start,
        "ext_peak_time_ms": t[p],
    }


def extract_targets(df):
    """What the HEAD felt (internal sensor), measured around the impact."""
    i = df.dropna(subset=["int_mag_g"])
    t = i["timestamp_ms"].to_numpy(float)
    near = (t >= IMPACT_MS - 30) & (t <= IMPACT_MS + 150)
    rot = (t >= IMPACT_MS - 30) & (t <= IMPACT_MS + 400)
    out = {"int_peak_g": i["int_mag_g"].to_numpy(float)[near].max()}
    if "int_gyro_dps" in i:   # only the old inside sensor had a gyroscope
        out["int_rot_peak_dps"] = i["int_gyro_dps"].to_numpy(float)[rot].max()
    return out


def build_dataset(folders):
    rows = []
    for folder in folders:
        if not (folder / "drop_log.csv").exists():
            continue
        for _, r in pd.read_csv(folder / "drop_log.csv").iterrows():
            path = folder / "drops" / r["file"]
            df = pd.read_csv(path)
            feats = extract_features(df)
            if feats is None or df["int_mag_g"].isna().all():
                continue
            rows.append({**r.to_dict(), "path": path.relative_to(PROJECT).as_posix(),
                         **feats, **extract_targets(df)})
    if not rows:
        return pd.DataFrame()
    data = pd.DataFrame(rows)
    ext_ok = (data["ext_clipped"] == "no") & (data["impact_gap_ms"] <= 5)
    data["use_for_g"] = ext_ok & (data["int_clipped"] == "no")
    data["use_for_rotation"] = False
    if "int_rot_peak_dps" in data:
        data["use_for_rotation"] = ext_ok & (data["gyro_clipped"] == "no") & data["int_rot_peak_dps"].notna()
    return data


# =========================================================================
# 2. Models and fair testing
# =========================================================================
def models_for(target):
    m = {}
    if target == "int_peak_g":
        m["Raw external reading"] = "raw"   # just trust the shell sensor: predicted head g = shell g
    m["Linear (peak only)"] = ("peak_only", LinearRegression())
    m["Ridge regression"] = ("all", make_pipeline(StandardScaler(), RidgeCV(alphas=np.logspace(-3, 3, 25))))
    m["Random forest"] = ("all", RandomForestRegressor(n_estimators=500, min_samples_leaf=2,
                                                       random_state=SEED, n_jobs=-1))
    return m


def xy(data, cols):
    return data[cols].to_numpy(float)


def evaluate(data, target):
    """Repeated 5-fold CV (5 x 10 = 50 tests) for scores, plus one 5-fold run for plots."""
    y = data[target].to_numpy(float)
    results, preds = [], {}
    rkf = RepeatedKFold(n_splits=5, n_repeats=10, random_state=SEED)
    kf = KFold(n_splits=5, shuffle=True, random_state=SEED)
    zone_groups = data["zone"].to_numpy()

    for name, spec in models_for(target).items():
        if spec == "raw":
            pred = data["ext_peak_g"].to_numpy(float)
            r2s = [r2_score(y, pred)]
            rmses = [np.sqrt(mean_squared_error(y, pred))]
            preds[name] = pred
            unseen_zone_r2 = r2s[0]
        else:
            which, model = spec
            X = xy(data, ["ext_peak_g"] if which == "peak_only" else FEATURES)
            r2s, rmses = [], []
            for tr, te in rkf.split(X):
                model.fit(X[tr], y[tr])
                p = model.predict(X[te])
                r2s.append(r2_score(y[te], p))
                rmses.append(np.sqrt(mean_squared_error(y[te], p)))
            preds[name] = cross_val_predict(model, X, y, cv=kf)
            # Harder test: predict a whole zone the model has never seen.
            if len(set(zone_groups)) > 1:
                uz = cross_val_predict(model, X, y, cv=LeaveOneGroupOut(), groups=zone_groups)
                unseen_zone_r2 = r2_score(y, uz)
            else:
                unseen_zone_r2 = np.nan
        results.append({
            "target": target, "model": name, "drops": len(y),
            "R2_mean": np.mean(r2s), "R2_sd": np.std(r2s),
            "RMSE_mean": np.mean(rmses), "RMSE_sd": np.std(rmses),
            "R2_unseen_zone": unseen_zone_r2,
        })
    return pd.DataFrame(results), preds


def fit_final(data, target):
    X, y = xy(data, FEATURES), data[target].to_numpy(float)
    rf = RandomForestRegressor(n_estimators=500, min_samples_leaf=2, random_state=SEED, n_jobs=-1).fit(X, y)
    ridge = make_pipeline(StandardScaler(), RidgeCV(alphas=np.logspace(-3, 3, 25))).fit(X, y)
    return rf, ridge


def sideline_check(y_true, y_pred_dict, threshold):
    """Would each method correctly flag the drops where the HEAD reached >= threshold g?"""
    actual = y_true >= threshold
    out = []
    for name, pred in y_pred_dict.items():
        flag = pred >= threshold
        tp, tn = int((flag & actual).sum()), int((~flag & ~actual).sum())
        fp, fn = int((flag & ~actual).sum()), int((~flag & actual).sum())
        out.append({
            "method": name, "threshold_g": threshold,
            "correct_pct": round(100 * (tp + tn) / len(actual), 1),
            "caught_hard_hits_pct (sensitivity)": round(100 * tp / max(tp + fn, 1), 1),
            "correctly_cleared_pct (specificity)": round(100 * tn / max(tn + fp, 1), 1),
            "false_alarms": fp, "missed_hard_hits": fn,
        })
    return pd.DataFrame(out)


# =========================================================================
# 3. Charts
# =========================================================================
def save(fig, name):
    CHARTS.mkdir(parents=True, exist_ok=True)
    fig.savefig(CHARTS / name)
    plt.close(fig)


def chart_attenuation(data):
    d = data[data["use_for_g"]]
    heights = sorted(d["height_cm"].unique())
    ext = d.groupby("height_cm")["ext_peak_g"].agg(["mean", "std"]).fillna(0)
    intl = d.groupby("height_cm")["int_peak_g"].agg(["mean", "std"]).fillna(0)
    x = np.arange(len(heights))
    w = 0.36
    fig, ax = plt.subplots(figsize=(7.5, 4.6))
    for off, s, colour, label in [(-w / 2 - 0.01, ext, BLUE, "Outside the helmet (shell)"),
                                  (w / 2 + 0.01, intl, ORANGE, "Inside (head)")]:
        ax.bar(x + off, s["mean"], w, yerr=s["std"], color=colour, label=label,
               error_kw={"ecolor": INK2, "elinewidth": 1, "capsize": 3})
        for xi, (m, sd) in zip(x + off, zip(s["mean"], s["std"])):
            ax.text(xi, m + sd + 0.4, f"{m:.1f}", ha="center", va="bottom", fontsize=10, color=INK)
    ax.set_xticks(x, [f"{h} cm" for h in heights])
    ax.set_xlabel("Drop height")
    ax.set_ylabel("Peak g-force (mean ± 1 SD)")
    ax.set_title("Impact on the shell and on the head, by drop height", loc="left")
    ax.legend(loc="upper left")
    ax.grid(axis="x", visible=False)
    save(fig, "1_shell_vs_head_by_height.png")


def chart_pred_vs_actual(y, preds, scores, target, unit, fname, title):
    names = list(preds)
    fig, axes = plt.subplots(1, len(names), figsize=(4.0 * len(names), 4.2), sharex=True, sharey=True)
    lo = min(y.min(), min(p.min() for p in preds.values()))
    hi = max(y.max(), max(p.max() for p in preds.values()))
    pad = 0.05 * (hi - lo)
    for ax, name in zip(np.atleast_1d(axes), names):
        s = scores[scores["model"] == name].iloc[0]
        ax.plot([lo - pad, hi + pad], [lo - pad, hi + pad], color=AXIS, lw=1.2, ls="--", zorder=1)
        ax.scatter(y, preds[name], s=26, color=BLUE, alpha=0.8, edgecolor="white", linewidth=0.8, zorder=2)
        ax.set_title(name, loc="left", fontsize=12)
        ax.text(0.03, 0.97, f"R² = {s['R2_mean']:.2f}\nerror ≈ {s['RMSE_mean']:.1f} {unit}",
                transform=ax.transAxes, va="top", fontsize=10, color=INK)
        ax.set_xlabel(f"Actual head {unit}")
        ax.set_aspect("equal", adjustable="box")
    np.atleast_1d(axes)[0].set_ylabel(f"Predicted head {unit}")
    fig.suptitle(title, x=0.01, ha="left", fontweight="bold", fontsize=13)
    fig.text(0.01, -0.02, "Each dot is one drop, predicted by a model that never saw it. "
             "Dashed line = perfect prediction.", fontsize=9, color=INK2)
    save(fig, fname)


def chart_error_bars(panels):
    """panels = [(scores, unit, title), ...]"""
    fig, axes = plt.subplots(1, len(panels), figsize=(5.5 * len(panels) + 1, 4.2))
    for ax, (sc, unit, title) in zip(np.atleast_1d(axes), panels):
        y = np.arange(len(sc))[::-1]
        ax.barh(y, sc["RMSE_mean"], xerr=sc["RMSE_sd"], color=BLUE, height=0.6,
                error_kw={"ecolor": INK2, "elinewidth": 1, "capsize": 3})
        for yi, v, sd in zip(y, sc["RMSE_mean"], sc["RMSE_sd"]):
            ax.text(v + sd + 0.02 * sc["RMSE_mean"].max(), yi, f"{v:.1f} {unit}", va="center", fontsize=10)
        ax.set_yticks(y, sc["model"])
        ax.set_xlabel(f"Average prediction error, RMSE ({unit}) - lower is better")
        ax.set_title(title, loc="left")
        ax.grid(axis="y", visible=False)
        ax.set_xlim(0, (sc["RMSE_mean"] + sc["RMSE_sd"]).max() * 1.3)
    fig.suptitle("How far off is each method?", x=0.01, ha="left", fontweight="bold", fontsize=13)
    fig.tight_layout()
    save(fig, "4_prediction_error_comparison.png")


def chart_importance(rf, fname, title):
    imp = pd.Series(rf.feature_importances_, index=FEATURES).sort_values()
    nice = {
        "ext_peak_g": "Peak g", "ext_fwd_peak_g": "Peak g, front-back", "ext_left_peak_g": "Peak g, side-side",
        "ext_up_peak_g": "Peak g, up-down", "ext_duration_ms": "Impact duration", "ext_rise_ms": "Rise time",
        "ext_impulse_g_ms": "Impulse (area)", "ext_jerk_g_per_ms": "Jerk (sharpness)",
        "ext_rebound_g": "Rebound",
    }
    fig, ax = plt.subplots(figsize=(7, 4.6))
    ax.barh([nice[i] for i in imp.index], imp.values * 100, color=BLUE, height=0.6)
    for yi, v in enumerate(imp.values * 100):
        ax.text(v + 0.5, yi, f"{v:.0f}%", va="center", fontsize=10)
    ax.set_xlabel("Importance to the random forest (%)")
    ax.set_title(title, loc="left")
    ax.grid(axis="y", visible=False)
    save(fig, fname)


def chart_rotation_by_zone(data):
    d = data[data["use_for_rotation"]]
    m = d.groupby(["zone", "height_cm"])["int_rot_peak_dps"].mean().unstack().reindex(ZONES)
    heights = sorted(m.columns)
    ramp = matplotlib.colors.LinearSegmentedColormap.from_list("height", [LIGHT_BLUE, BLUE, DARK_BLUE])
    x = np.arange(len(ZONES))
    w = 0.78 / len(heights)
    fig, ax = plt.subplots(figsize=(8.5, 4.6))
    for k, h in enumerate(heights):
        ax.bar(x + (k - (len(heights) - 1) / 2) * (w + 0.015), m[h], w,
               color=ramp(k / max(len(heights) - 1, 1)), label=f"{h} cm")
    ax.set_xticks(x, [z.capitalize() for z in ZONES])
    ax.set_xlabel("Where the helmet hit")
    ax.set_ylabel("Peak head rotation (°/s, mean)")
    ax.set_title("Head rotation by impact zone", loc="left")
    ax.legend(title="Drop height", loc="upper right")
    ax.grid(axis="x", visible=False)
    save(fig, "6_head_rotation_by_zone.png")


def chart_example(data):
    # A typical clean drop from the highest height: the one closest to the median shell peak
    d = data[data["use_for_g"]]
    d = d[d["height_cm"] == d["height_cm"].max()]
    row = d.iloc[(d["ext_peak_g"] - d["ext_peak_g"].median()).abs().argmin()]
    df = pd.read_csv(PROJECT / row["path"])
    w = df[(df["timestamp_ms"] >= IMPACT_MS - 30) & (df["timestamp_ms"] <= IMPACT_MS + 80)]
    t = w["timestamp_ms"] - row["ext_peak_time_ms"]
    fig, ax = plt.subplots(figsize=(8, 4.4))
    ax.plot(t, w["ext_mag_g"], color=BLUE, lw=2, label="Outside (shell)")
    ax.plot(t, w["int_mag_g"], color=ORANGE, lw=2, label="Inside (head)")
    i_pk = w["int_mag_g"].idxmax()
    ax.annotate(f"Shell peak {row['ext_peak_g']:.1f} g", (0, row["ext_peak_g"]),
                xytext=(8, -4), textcoords="offset points", fontsize=10)
    ax.annotate(f"Head peak {w.loc[i_pk, 'int_mag_g']:.1f} g",
                (w.loc[i_pk, "timestamp_ms"] - row["ext_peak_time_ms"], w.loc[i_pk, "int_mag_g"]),
                xytext=(8, 0), textcoords="offset points", fontsize=10)
    ax.set_xlabel("Time from shell peak (ms)")
    ax.set_ylabel("g-force")
    ax.set_title(f"One impact up close ({row['height_cm']} cm, {row['zone']} zone)", loc="left")
    ax.legend(loc="upper right")
    save(fig, "7_one_impact_up_close.png")


# =========================================================================
# 4. Run everything
# =========================================================================
def train_target(data, target, unit, short, pred_chart, importance_chart, words, decimals):
    """Test, train and save everything for one target. Returns (scores, predictions)."""
    y = data[target].to_numpy(float)
    scores, preds = evaluate(data, target)
    column = {"int_peak_g": "actual_head_g", "int_rot_peak_dps": "actual_head_rot_dps"}[target]
    pd.DataFrame({"file": data["file"], column: y, **{f"pred_{k}": v for k, v in preds.items()}}) \
        .round(decimals).to_csv(OUT / f"predictions_{short}.csv", index=False)
    rf, ridge = fit_final(data, target)
    joblib.dump({"features": FEATURES, "rf": rf, "ridge": ridge}, OUT / "models" / f"{short}_model.joblib")
    chart_pred_vs_actual(y, preds, scores, target, unit, pred_chart, f"Predicting {words} from the shell sensor")
    chart_importance(rf, importance_chart, f"What the model uses to predict {words}")
    return scores, preds


def main():
    global OUT, CHARTS
    parser = argparse.ArgumentParser(description="Train and test the head-impact models.")
    parser.add_argument("--data", choices=list(DATASETS), default="new",
                        help="which drops to use: new = 200 g sensors (default), old = first 115 drops, all = both")
    parser.add_argument("--threshold", type=float, default=SIDELINE_THRESHOLD_G,
                        help=f"head g that counts as a hard hit in the sideline check (default {SIDELINE_THRESHOLD_G:g})")
    args = parser.parse_args()
    folders, OUT = DATASETS[args.data]
    CHARTS = OUT / "charts"

    print("Reading drops and measuring features...")
    data = build_dataset(folders)
    dg = data[data["use_for_g"]].reset_index(drop=True) if len(data) else data
    if len(dg) < MIN_DROPS:
        sys.exit(f"Only {len(dg)} good drops so far - training needs at least {MIN_DROPS}. "
                 "Record more drops first (python helmet.py).")
    dr = data[data["use_for_rotation"]].reset_index(drop=True)
    has_rotation = len(dr) >= MIN_DROPS
    print(f"  {len(data)} drops read: {len(dg)} usable for head g-force"
          + (f", {len(dr)} for head rotation" if has_rotation else " (no gyroscope, so no rotation model)"))

    (OUT / "models").mkdir(parents=True, exist_ok=True)
    data.to_csv(OUT / "features_and_targets.csv", index=False)

    print("Training, cross-validating and drawing charts (this takes a minute)...")
    scores_g, preds_g = train_target(dg, "int_peak_g", "g", "head_g", "2_predicted_vs_actual_head_g.png",
                                     "5a_what_matters_head_g.png", "head g-force", 3)
    panels = [(scores_g, "g", "Head g-force")]
    if has_rotation:
        scores_r, _ = train_target(dr, "int_rot_peak_dps", "°/s", "head_rotation",
                                   "3_predicted_vs_actual_head_rotation.png",
                                   "5b_what_matters_head_rotation.png", "head rotation", 2)
        panels.append((scores_r, "°/s", "Head rotation speed"))
        chart_rotation_by_zone(data)
    scores = pd.concat([p[0] for p in panels]).round(3)
    scores.to_csv(OUT / "model_scores.csv", index=False)
    side = sideline_check(dg["int_peak_g"].to_numpy(), preds_g, args.threshold)
    side.to_csv(OUT / "sideline_check.csv", index=False)
    chart_attenuation(data)
    chart_error_bars(panels)
    chart_example(data)

    pd.set_option("display.width", 160)
    print("\n=== Model scores (5-fold CV repeated 10x; 'unseen zone' = trained without that zone) ===")
    print(scores[["target", "model", "drops", "R2_mean", "R2_sd", "RMSE_mean", "RMSE_sd", "R2_unseen_zone"]]
          .to_string(index=False))
    print(f"\n=== Sideline check: flag drops where the head reached >= {args.threshold:g} g ===")
    print(side.to_string(index=False))
    print(f"\nEverything saved in {OUT}")


if __name__ == "__main__":
    main()
