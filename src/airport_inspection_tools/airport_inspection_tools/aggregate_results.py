import argparse
from collections import defaultdict
from pathlib import Path

from .v22_common import (
    ABLATION_METHODS,
    AGGREGATE_OUTPUTS,
    EXPERIMENT_RESULT_FIELDS,
    METRIC_COLUMNS,
    METRIC_FILE_FIELDS,
    all_results_dir,
    experiment_root,
    fnum,
    grouped,
    is_main_run,
    read_csv,
    stat_row,
    workspace_root,
    write_csv,
)


def collect_metric_rows(exp_root, metric_name):
    rows = []
    for run_dir in sorted(Path(exp_root).glob("v22_*")):
        if not run_dir.is_dir():
            continue
        path = run_dir / "metrics" / metric_name
        if not path.exists():
            continue
        rows.extend(read_csv(path))
    return rows


def write_statistical_summary(out_dir, all_rows):
    fields = ["metric", "method_name", "n", "mean", "std", "median", "min", "max", "ci95"]
    rows = []
    main_rows = [row for row in all_rows if is_main_run(row)]
    for metric, column in METRIC_COLUMNS.items():
        for (method,), group_rows in grouped(main_rows, "method_name").items():
            values = [fnum(row.get(column)) for row in group_rows]
            row = stat_row(method, values)
            rows.append({
                "metric": metric,
                "method_name": method,
                "n": row["n"],
                "mean": row["mean"],
                "std": row["std"],
                "median": row["median"],
                "min": row["min"],
                "max": row["max"],
                "ci95": row["ci95"],
            })
    write_csv(out_dir / "statistical_summary.csv", fields, rows)
    return rows


def write_statistical_tests(out_dir, all_rows):
    fields = ["metric", "method_a", "method_b", "test_name", "p_value", "significant"]
    rows = []
    main_rows = [row for row in all_rows if is_main_run(row)]
    try:
        from scipy import stats
    except Exception:
        stats = None
    for metric, column in METRIC_COLUMNS.items():
        by_method = defaultdict(list)
        for row in main_rows:
            by_method[row["method_name"]].append(fnum(row.get(column)))
        ours = by_method.get("ours", [])
        for baseline in ["fixed", "fixed_quality", "random_reacq"]:
            other = by_method.get(baseline, [])
            if stats is not None and len(ours) >= 2 and len(other) >= 2:
                try:
                    _, p_value = stats.ttest_ind(ours, other, equal_var=False)
                    test_name = "welch_ttest"
                except Exception:
                    _, p_value = stats.mannwhitneyu(ours, other, alternative="two-sided")
                    test_name = "mann_whitney_u"
            else:
                p_value = ""
                test_name = "not_available"
            rows.append({
                "metric": metric,
                "method_a": "ours",
                "method_b": baseline,
                "test_name": test_name,
                "p_value": round(float(p_value), 8) if p_value != "" else "",
                "significant": bool(p_value != "" and float(p_value) < 0.05),
            })
    write_csv(out_dir / "statistical_tests.csv", fields, rows)
    return rows


def write_ablation_summary(out_dir, all_rows):
    fields = ["method_name", "n", "ECR", "Mean_Q", "RecoveryRate", "Num_Reacquisition", "Inspection_Time", "Travel_Distance"]
    rows = []
    ablation_rows = [row for row in all_rows if row.get("method_name") in ABLATION_METHODS and row.get("run_id", "").startswith("v22_ablation_")]
    for (method,), group_rows in grouped(ablation_rows, "method_name").items():
        rows.append({
            "method_name": method,
            "n": len(group_rows),
            "ECR": round(sum(fnum(r["evidence_coverage_after"]) for r in group_rows) / float(len(group_rows) or 1), 5),
            "Mean_Q": round(sum(fnum(r["mean_quality_after"]) for r in group_rows) / float(len(group_rows) or 1), 5),
            "RecoveryRate": round(sum(fnum(r["recovery_rate"]) for r in group_rows) / float(len(group_rows) or 1), 5),
            "Num_Reacquisition": round(sum(fnum(r["num_reacquisition"]) for r in group_rows) / float(len(group_rows) or 1), 5),
            "Inspection_Time": round(sum(fnum(r["inspection_time"]) for r in group_rows) / float(len(group_rows) or 1), 5),
            "Travel_Distance": round(sum(fnum(r["travel_distance"]) for r in group_rows) / float(len(group_rows) or 1), 5),
        })
    order = {name: idx for idx, name in enumerate(ABLATION_METHODS)}
    rows.sort(key=lambda row: order.get(row["method_name"], 99))
    write_csv(out_dir / "ablation_results.csv", fields, rows)
    return rows


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--workspace", default="")
    args = parser.parse_args()
    ws = Path(args.workspace).expanduser().resolve() if args.workspace else workspace_root()
    exp = experiment_root(ws)
    out = all_results_dir(ws)

    merged = {}
    for metric_file, out_name in AGGREGATE_OUTPUTS.items():
        rows = collect_metric_rows(exp, metric_file)
        fields = METRIC_FILE_FIELDS[metric_file]
        write_csv(out / out_name, fields, rows)
        merged[metric_file] = rows

    all_rows = merged.get("experiment_result.csv", [])
    write_csv(out / "experiment_result_merged.csv", EXPERIMENT_RESULT_FIELDS, all_rows)
    write_statistical_summary(out, all_rows)
    write_statistical_tests(out, all_rows)
    write_ablation_summary(out, all_rows)

    print(f"runs_merged={len(all_rows)}")
    print(f"main_runs={sum(1 for row in all_rows if is_main_run(row))}")
    print(f"all_results={out / 'all_results.csv'}")


if __name__ == "__main__":
    main()
