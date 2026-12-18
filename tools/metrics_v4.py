#!/usr/bin/env python3
"""Re-evaluate into a new analysis directory; aggregate explicitly selected v4 runs."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import shutil
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "RoadTailBench"))
sys.path.insert(0, str(ROOT))
from leaderboard.core.io import load_json, load_jsonl, save_json
from leaderboard.core.metrics_csv import save_metrics_csv
from leaderboard.metrics.completion_policy import evaluation_config
from leaderboard.metrics.evaluator import evaluate_leaderboard
from leaderboard.metrics.scenario_pass_rate import aggregate_scenario_pass, review_saved_outcome
from rtb_native.record_integrity import setup_integrity_findings


def new_analysis_directory(path):
    path = path.resolve()
    outputs = ROOT / "RoadTailBench" / "outputs"
    if path == outputs or outputs in path.parents:
        raise ValueError("Use a NEW independent analysis directory outside historical outputs")
    path.mkdir(parents=True, exist_ok=False)
    return path


def csv_file(path, columns, rows):
    with path.open("w", encoding="utf-8-sig", newline="") as file:
        writer = csv.DictWriter(file, fieldnames=columns)
        writer.writeheader()
        writer.writerows(rows)


def reevaluate(args):
    runs = [path.resolve() for path in args.run_dir]
    if len(set(runs)) != len(runs):
        raise ValueError("Duplicate source runs")
    prepared = []
    for run in runs:
        frames_path, config_path = run / "leaderboard_frame_log.jsonl", run / "leaderboard_scenario_config.json"
        frames, config = load_jsonl(frames_path), load_json(config_path)
        summary = load_json(run / "leaderboard_run_summary.json") if (run / "leaderboard_run_summary.json").is_file() else {}
        exit_record = load_json(run / "exit.json") if (run / "exit.json").is_file() else {}
        if exit_record.get("returncode") not in (None, 0):
            summary["error"] = summary.get("error") or exit_record.get("error") or "source launcher exited nonzero"
        log = run / "scenario_stdout.log"
        config = evaluation_config(config, summary, args.ego_mode,
                                   log.read_text(encoding="utf-8", errors="replace") if log.is_file() else None)
        spec = run / "agent_spec.json"
        model = args.model or (load_json(spec).get("name") if spec.is_file() else None)
        if not model:
            raise ValueError("Cannot infer model identity for %s; specify --model (e.g. expert_replay)" % run)
        source_hashes = {p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in (frames_path, config_path)}
        prepared.append((run, frames, config, summary, model, source_hashes))
    out = new_analysis_directory(args.output_dir)
    manifest = []
    for index, (run, frames, config, summary, model, source_hashes) in enumerate(prepared):
        target = out / ("%04d_" % index + run.name)
        target.mkdir()
        # Preserve copied evidence, with the explicitly resolved mode/summary;
        # no new metadata is silently substituted into archived configurations.
        shutil.copyfile(run / "leaderboard_frame_log.jsonl", target / "leaderboard_frame_log.jsonl")
        save_json(target / "leaderboard_scenario_config.json", config)
        save_json(target / "leaderboard_run_summary.json", summary)
        metrics = evaluate_leaderboard(frames, config)
        save_json(target / "leaderboard_metrics.json", metrics)
        save_metrics_csv(target / "leaderboard_metrics.csv", metrics)
        save_json(target / "reevaluation_provenance.json", dict(source_run=str(run), source_sha256=source_hashes,
            source_metric_schema=load_json(run / "leaderboard_metrics.json").get("evaluation_schema_version")
                if (run / "leaderboard_metrics.json").is_file() else None,
            metric_schema=metrics["evaluation_schema_version"], ego_mode=config["evaluation_ego_mode"],
            metadata_policy="archived configuration retained; no RTB124 endpoint replacement in historical runs"))
        manifest.append(dict(model=model, run_dir=str(target), source_run=str(run)))
    save_json(out / "runs_manifest.json", dict(runs=manifest))
    print(out / "runs_manifest.json")
    return 0


def aggregate(args):
    document = load_json(args.manifest)
    entries = document.get("runs") if isinstance(document, dict) else document
    if not isinstance(entries, list) or not entries:
        raise ValueError("Manifest requires nonempty runs list of {model, run_dir}")
    groups, paths, configurations = {}, set(), {}
    for item in entries:
        run = Path(item["run_dir"])
        if not run.is_absolute():
            run = args.manifest.resolve().parent / run
        run = run.resolve()
        model = str(item["model"])
        if run in paths:
            raise ValueError("Duplicate run directory in manifest: " + str(run))
        paths.add(run)
        result = load_json(run / "leaderboard_metrics.json")
        if result.get("evaluation_schema_version") != "roadtailbench.metrics.v4":
            raise ValueError("Re-evaluate v2/v3 data into a new directory before aggregation: " + str(run))
        config = load_json(run / "leaderboard_scenario_config.json")
        summary_path = run / "leaderboard_run_summary.json"
        summary = load_json(summary_path) if summary_path.is_file() else {}
        outcome = review_saved_outcome(result["metrics"]["scenario_pass"]["details"],
                                       result["metrics"]["route_completion"], summary)
        # Also inspect source lifecycle: metric files alone cannot turn a
        # crashed/diagnostic attempt into an observed complete test.
        for name in ("leaderboard_run_summary.json", "exit.json"):
            path = run / name
            record = load_json(path) if path.is_file() else {}
            if (record.get("returncode") not in (None, 0) or record.get("error") or
                    record.get("status") in ("diagnostic", "interrupted", "carla_crashed") or
                    record.get("termination_reason") in ("diagnostic_window", "interrupted", "user_interrupt")):
                outcome["valid"] = False
                outcome.setdefault("invalid_reasons", []).append("source_lifecycle_incomplete")
        # Prevent a copied re-evaluation and its source from counting twice.
        provenance = run / "reevaluation_provenance.json"
        identity = str(Path(load_json(provenance)["source_run"]).resolve()) if provenance.is_file() else str(run)
        findings = setup_integrity_findings(Path(identity))
        if findings:
            outcome.update(valid=False, passed=False, integrity_findings=findings)
        if any(r["source_identity"] == identity for r in groups.get(model, [])):
            raise ValueError("Same source run selected twice for model " + model)
        scene = result["scenario_id"]
        # Repeated observations of one scene must use the same task metadata
        # and evaluation mode, including legacy/corrected RTB124 routes.
        task = {key: value for key, value in config.items() if key not in (
            "runtime_summary", "completion_evidence", "runtime_framework", "route_id", "ego_mode")}
        task["evaluation_ego_mode"] = result.get("ego_mode")
        fingerprint = hashlib.sha256(json.dumps(task, sort_keys=True, ensure_ascii=False).encode()).hexdigest()
        key = (model, scene)
        if outcome["valid"] and key in configurations and configurations[key] != fingerprint:
            raise ValueError("Different task configurations for same model/scene; aggregate separately: " + str(key))
        if outcome["valid"]:
            configurations[key] = fingerprint
        outcome.update(scene_id=scene, run_dir=str(run), source_identity=identity)
        groups.setdefault(model, []).append(outcome)
    results = {model: aggregate_scenario_pass(records) for model, records in groups.items()}
    out = new_analysis_directory(args.output_dir)
    save_json(out / "passability_summary.json", dict(schema_version="roadtailbench.passability.v1", models=results,
        manifest=str(args.manifest.resolve()), selection="explicit runs; no automatic retry deduplication",
        comparison_note="Compare models on the same intended scene set and repetitions; missing scenes are not imputed failures"))
    csv_file(out / "paper_scores.csv", ["model", "BC", "HC", "SP", "scene_count", "valid_run_count", "excluded_run_count"],
        [dict(model=model, BC=data["behavioral_capability"], HC=data["hazard_capability"], SP=data["scenario_passability"],
              **{key:data[key] for key in ("scene_count", "valid_run_count", "excluded_run_count")})
         for model, data in results.items()])
    csv_file(out / "label_pass_rates.csv", ["model", "family", "label", "scene_count", "pass_rate"],
        [dict(model=model, family=family, label=label, **value) for model, data in results.items()
         for family, group in data["label_families"].items() for label, value in group["labels"].items()])
    csv_file(out / "scenario_pass_proportions.csv", ["model", "scene_id", "valid_runs", "pass_proportion"],
        [dict(model=model, scene_id=scene, valid_runs=value["valid_runs"], pass_proportion=value["pass_proportion"])
         for model, data in results.items() for scene, value in data["scenes"].items()])
    if args.plot:
        plot_aggregate(results, out)
    print(out / "passability_summary.json")
    return 0


def plot_aggregate(results, out):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Patch
    from leaderboard.cli.plot_run import apply_plot_style, save_figure_bundle
    apply_plot_style(plt, "nc")
    models = list(results)
    legend_handles = [Patch(color=plt.get_cmap("tab10")(i % 10), label=model) for i, model in enumerate(models)]
    width = .8 / len(models)
    categories = [("behavioral_capability", "Behavioral Capability (BC)"),
                  ("hazard_capability", "Hazard Capability (HC)"),
                  ("scenario_passability", "Scenario Passability (SP)"),
                  ("overall_scenario_pass_rate", "Overall scene pass rate")]
    fig, ax = plt.subplots(figsize=(11, 5), constrained_layout=True)
    for index, model in enumerate(models):
        color = plt.get_cmap("tab10")(index % 10)
        for column, (key, _) in enumerate(categories):
            value = results[model][key]
            position = column - .4 + width * (index + .5)
            if value is None:
                ax.text(position, .02, "N/A", ha="center", rotation=90, fontsize=7)
                continue
            ax.bar([position], [value], width=width, color=color, label=model if column == 0 else None)
            ax.text(position, min(1.03, value + .015), "%.2f%%" % (100*value), ha="center", fontsize=7)
    ax.set_xticks(range(len(categories)), [label for _, label in categories])
    ax.set_ylim(0, 1.08)
    ax.set_ylabel("pass proportion (0–1)")
    ax.set_title("Scenario-equal label macro averages; invalid runs excluded")
    ax.legend(handles=legend_handles, fontsize=7)
    save_figure_bundle(fig, out / "paper_passability.svg")
    plt.close(fig)
    for family, title in (("ego_action", "Behavior-label pass rates"), ("hazard_type", "Road-hazard-label pass rates")):
        labels = list(next(iter(results.values()))["label_families"][family]["labels"])
        fig, ax = plt.subplots(figsize=(13, 5), constrained_layout=True)
        for index, model in enumerate(models):
            color = plt.get_cmap("tab10")(index % 10)
            for column, label in enumerate(labels):
                value = results[model]["label_families"][family]["labels"][label]["pass_rate"]
                position = column - .4 + width * (index + .5)
                if value is None:
                    ax.text(position, .02, "N/A", ha="center", rotation=90, fontsize=6)
                else:
                    ax.bar([position], [value], width=width, color=color, label=model if column == 0 else None)
        ax.set_xticks(range(len(labels)), [label.replace("_", " ") for label in labels], rotation=25, ha="right")
        ax.set_ylim(0, 1.08)
        ax.set_ylabel("scene-equal pass rate (0–1)")
        ax.set_title(title + "; unsampled labels are N/A")
        ax.legend(handles=legend_handles, fontsize=7)
        save_figure_bundle(fig, out / (family + "_pass_rates.svg"))
        plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="action", required=True)
    reeval = commands.add_parser("reevaluate", help="Write updated metrics in a new independent analysis directory")
    reeval.add_argument("--run-dir", action="append", type=Path, required=True)
    reeval.add_argument("--output-dir", type=Path, required=True)
    reeval.add_argument("--ego-mode", choices=("scene_ego", "agent_ego"), required=True)
    reeval.add_argument("--model", help="Override model identity, required for expert/old data without agent_spec")
    reeval.set_defaults(func=reevaluate)
    agg = commands.add_parser("aggregate", help="Scene-equal and label-equal BC/HC/SP from explicit selected runs")
    agg.add_argument("--manifest", type=Path, required=True)
    agg.add_argument("--output-dir", type=Path, required=True)
    agg.add_argument("--plot", action="store_true", help="Export paper BC/HC/SP and label charts as SVG/PDF/TIFF")
    agg.set_defaults(func=aggregate)
    args = parser.parse_args()
    try:
        return args.func(args)
    except (OSError, ValueError, KeyError) as exc:
        parser.exit(1, "METRICS_V4_ERROR: " + str(exc) + "\n")


if __name__ == "__main__":
    sys.exit(main())
