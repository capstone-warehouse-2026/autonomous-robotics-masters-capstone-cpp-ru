"""Воспроизвести оценку G1 двумя исполняемыми файлами C++."""
import argparse
from collections import Counter
from concurrent.futures import ThreadPoolExecutor
import csv
from decimal import Decimal, InvalidOperation
import hashlib
import json
import math
import os
from pathlib import Path
import re
import subprocess

METHODS = ("A", "B", "B-no-history")
SCENARIOS = {"nominal","slip","low_geometry","imu_dropout","lidar_dropout"}


def verify(path, digest):
    actual = hashlib.sha256(path.read_bytes()).hexdigest()
    if actual != digest:
        raise ValueError(f"Artifact hash mismatch: {path}")


def safe_id(value):
    if not isinstance(value,str) or not re.fullmatch(r"[a-zA-Z0-9_-]+", value):
        raise ValueError(f"Invalid identifier: {value}")
    return value


def selected_cases(inputs, scenario, case):
    manifest = json.loads((inputs / "index.json").read_text())
    if not isinstance(manifest,dict) or manifest.get("schema") != 1:
        raise ValueError("Unsupported course dataset schema")
    # Проверить всю запланированную матрицу до диагностического отбора;
    # иначе выбранный случай может скрыть повторные ID в другой части реестра.
    cases=manifest.get("cases")
    if not isinstance(cases,list) or not cases:
        raise ValueError("Course index needs a nonempty case matrix")
    ids=set()
    for entry in cases:
        if not isinstance(entry,dict):
            raise ValueError("Invalid course case")
        identifier=safe_id(entry.get("id"))
        if identifier in ids:
            raise ValueError("Duplicate episode identifier")
        ids.add(identifier)
        safe_id(entry.get("scenario"))
        safe_id(entry.get("layout"))
        seed=entry.get("scenario_seed")
        if type(seed) is not int or seed<0:
            raise ValueError("Invalid scenario seed")
        variants=entry.get("variants")
        if not isinstance(variants,dict) or not variants:
            raise ValueError("Missing episode variants")
        for variant,item in variants.items():
            safe_id(variant)
            if not isinstance(item,dict):
                raise ValueError("Invalid episode variant")
            hashes=item.get("hashes",{})
            if not isinstance(hashes,dict) or any(
                    not isinstance(hashes.get(name),str) or
                    not re.fullmatch(r"[0-9a-f]{64}",hashes[name])
                    for name in ("map.txt","events.txt","ground_truth.csv")):
                raise ValueError("Missing/invalid variant artifact hashes")
            initial=item.get("initial")
            if not isinstance(initial,list) or len(initial)!=3 or any(
                    not isinstance(value,(int,float)) or not math.isfinite(value) for value in initial):
                raise ValueError("Invalid initial pose")
    for value in (scenario,case):
        if value is not None:
            safe_id(value)
    entries = [entry for entry in manifest["cases"]
               if (scenario is None or entry["scenario"] == scenario)
               and (case is None or entry["id"] == case)]
    ids = [safe_id(entry["id"]) for entry in entries]
    if not ids or len(set(ids)) != len(ids):
        raise ValueError("Missing episodes or duplicate episode identifier")
    return manifest, entries


def stamp_ns(value):
    """Восстановить наносекунды ROS из десятичных секунд, записанных C++ без потери точности."""
    try:
        stamp=Decimal(value)
        if not stamp.is_finite() or stamp<0 or stamp*10**9>2**63-1:
            raise ValueError("Invalid event timestamp")
        return int((stamp*10**9).to_integral_value())
    except (InvalidOperation,TypeError) as error:
        raise ValueError("Invalid event timestamp") from error


def expected_support(path):
    """Ожидаемые строки воспроизведения без оценки поз или метрик средствами Python.

    Экспорт содержит один эпизод с монотонным временем. Воспроизведение
    выдаёт каждое принятое колёсное измерение и каждый скан после первого
    колёсного измерения, даже при неуспешном совмещении. Сравнение всей
    входной последовательности проверяет полноту без догадок по редким
    выходам и без предположения, что достигнуты номинальные 50 Гц.
    """
    rows=[]
    previous={}
    wheel_seen=False
    with path.open() as stream:
        for line in stream:
            if not line.strip():
                continue
            fields=line.split(maxsplit=2)
            if len(fields)<2 or fields[0] not in ("W","S"):
                raise ValueError(f"Invalid replay event: {path}")
            kind,stamp=fields[0],stamp_ns(fields[1])
            if kind in previous and stamp<=previous[kind]:
                raise ValueError(f"Duplicate/backward input event: {path}")
            previous[kind]=stamp
            wheel_seen=wheel_seen or kind=="W"
            if wheel_seen:
                rows.append((kind,stamp))
    if not rows:
        raise ValueError(f"No wheel event support: {path}")
    return rows


def validate_prediction_support(path, expected):
    try:
        with path.open(newline="") as stream:
            reader=csv.DictReader(stream)
            if not reader.fieldnames or len(set(reader.fieldnames))!=len(reader.fieldnames) or not {
                    "kind","stamp"}.issubset(reader.fieldnames):
                raise ValueError(f"Invalid prediction header: {path}")
            rows=[]
            for row in reader:
                if row.get("kind") not in ("W","S") or None in row:
                    raise ValueError(f"Invalid prediction event: {path}")
                rows.append((row["kind"],stamp_ns(row["stamp"])))
    except OSError as error:
        raise ValueError(f"Missing prediction output: {path}") from error
    if not rows or rows!=expected:
        raise ValueError(f"Incomplete, duplicate or mismatched prediction support: {path}")


def infer(entry, args, contract):
    case = safe_id(entry["id"])
    output = args.predictions / case
    output.mkdir(parents=True, exist_ok=False)
    for variant, item in entry["variants"].items():
        source = args.inputs / case / safe_id(variant)
        verify(source / "map.txt", item["hashes"]["map.txt"])
        verify(source / "events.txt", item["hashes"]["events.txt"])
        support=expected_support(source / "events.txt")
        work = output / variant
        work.mkdir()
        initial = [str(value) for value in item["initial"]]
        for method in METHODS:
            model = str(args.model / method / "model.txt") if method != "A" else "-"
            mode = "classical" if method == "A" else "learned"
            environment=os.environ.copy()
            environment["G1_INFERENCE_TIMING_OUTPUT"]=str((work/f"{method}-inference.csv").resolve())
            with (work / f"{method}.log").open("w") as log:
                subprocess.run([str(args.executable), str(source / "map.txt"), str(source / "events.txt"),
                                str(work / f"{method}.csv"), mode, model, *initial, str(contract["classical_scale"])],
                               check=True, stdout=log, stderr=subprocess.STDOUT, env=environment)
            if "model status: ok" not in (work / f"{method}.log").read_text():
                raise ValueError(f"C++ replay did not validate the model: {case}, {variant}, {method}")
            validate_prediction_support(work/f"{method}.csv",support)


def score(entry, args):
    case = safe_id(entry["id"])
    outcomes = {}
    window = entry.get("window_sim_s")
    boundaries = [str(int(Decimal(value) * 10**9)) for value in window] if window else []
    for variant, item in entry["variants"].items():
        variant = safe_id(variant)
        source=args.inputs/case/variant
        verify(source/"map.txt",item["hashes"]["map.txt"])
        verify(source/"events.txt",item["hashes"]["events.txt"])
        support=expected_support(source/"events.txt")
        gt = args.truth / case / variant / "ground_truth.csv"
        verify(gt, item["hashes"]["ground_truth.csv"])
        output = args.predictions / case / variant
        # Все методы должны покрывать одну и ту же входную последовательность W/S с проверенными хешами
        # до того, как C++-оценщик сможет посчитать метрики любого метода этой пары.
        for method in METHODS:
            validate_prediction_support(output/f"{method}.csv",support)
        outcomes[variant] = {
            method: json.loads(subprocess.check_output([str(args.executable), str(gt),
                               str(output / f"{method}.csv"), *boundaries], text=True))
            for method in METHODS
        }
    return {"id":case, "layout":entry["layout"], "scenario":entry["scenario"], "variants":outcomes,
            "input_hashes":{variant:{name:item["hashes"][name] for name in ("map.txt","events.txt")}
                            for variant,item in entry["variants"].items()}}


def aggregate(executable, destination, name, rows, metric_a, metric_b):
    path = destination / f"{name}.csv"
    with path.open("w", newline="") as stream:
        out = csv.writer(stream)
        out.writerow(["layout","A_m","B_m"])
        out.writerows((row["layout"], metric_a(row), metric_b(row)) for row in rows)
    return json.loads(subprocess.check_output([str(executable),"--paired",str(path)],text=True))


def summarize(scores, args):
    ids=[safe_id(row["id"]) for row in scores]
    if not ids or len(ids)!=len(set(ids)):
        raise ValueError("Missing scores or duplicate scored episode identifier")
    groups={}
    for row in scores:
        safe_id(row["layout"])
        groups.setdefault(safe_id(row["scenario"]),[]).append(row)
    diagnostic=getattr(args,"case",None) is not None
    matrix={scenario:dict(sorted(Counter(row["layout"] for row in rows).items()))
            for scenario,rows in groups.items()}
    context={"schema":1,"diagnostic_only":diagnostic,"episodes":len(scores),
             "case":getattr(args,"case",None),"scenario":getattr(args,"scenario",None),
             "matrix":matrix,"prediction_support":"exact hash-locked input W/S kind and nanosecond stamps",
             "scope":"matrix shape, unique primary input hashes and complete saved output support; split/model provenance checked separately"}
    if diagnostic:
        if (args.results/"summary.json").exists():
            raise ValueError("Use a fresh result directory for diagnostic case selection")
        (args.results/"evaluation-context.json").write_text(json.dumps(context,indent=2)+"\n")
        return
    # Низкоуровневая парная C++-оценка не устанавливает независимость эпизодов
    # и полноту матрицы по CSV с планировкой и значением. Проверить состав матрицы
    # и повторяющиеся исходные входы здесь, до расчёта интервалов средствами C++.
    requested=getattr(args,"scenario",None)
    expected_scenarios={requested} if requested is not None else SCENARIOS
    if set(groups)!=expected_scenarios:
        raise ValueError("Incomplete course matrix: missing or unexpected scenario family")
    for scenario,rows in groups.items():
        if len(rows)!=20 or sorted(matrix[scenario].values())!=[10,10]:
            raise ValueError(f"Incomplete course matrix: {scenario} needs 20 episodes (10+10 layouts)")
        variants=set(rows[0]["variants"])
        if variants not in ({"observed"},{"intact","gap"}) or any(
                set(row["variants"])!=variants or any(set(methods)!=set(METHODS)
                for methods in row["variants"].values()) for row in rows):
            raise ValueError(f"Incomplete method/variant matrix: {scenario}")
        primary="gap" if "gap" in variants else "observed"
        inputs=[]
        for row in rows:
            hashes=row.get("input_hashes",{}).get(primary,{})
            if any(not isinstance(hashes.get(name),str) or not re.fullmatch(r"[0-9a-f]{64}",hashes[name])
                   for name in ("map.txt","events.txt")):
                raise ValueError("Missing primary input provenance for course summary")
            inputs.append((hashes["map.txt"],hashes["events.txt"]))
        if len(set(inputs))!=len(inputs):
            raise ValueError(f"Repeated primary input cannot count as independent episodes: {scenario}")
    result = {}
    for scenario in sorted({row["scenario"] for row in scores}):
        rows = [row for row in scores if row["scenario"] == scenario]
        if len({row["layout"] for row in rows}) < 2:
            continue
        has_gap = "gap" in rows[0]["variants"]
        variant, metric = ("gap", "ate_rmse_window_m") if has_gap else ("observed", "ate_rmse_m")
        values = lambda method: lambda row: row["variants"][variant][method][metric]
        primary = aggregate(args.executable,args.results,scenario,rows,values("A"),values("B"))
        history = aggregate(args.executable,args.results,scenario+"-ablation",rows,values("A"),values("B-no-history"))
        result[scenario] = {"primary":primary, "ablation":history, "window":metric}
        if has_gap:
            for method in ("A","B"):
                intact = lambda row: row["variants"]["intact"][method][metric]
                penalty = aggregate(args.executable,args.results,f"{scenario}-penalty-{method}",rows,
                                    intact,values(method))
                result[scenario][f"{method}_gap_minus_intact"] = penalty
            def penalty(method):
                return lambda row: row["variants"]["gap"][method][metric] - row["variants"]["intact"][method][metric]
            result[scenario]["difference_of_gap_penalties"] = aggregate(
                args.executable,args.results,f"{scenario}-penalty-difference",rows,penalty("A"),penalty("B"))
    (args.results / "summary.json").write_text(json.dumps(result,indent=2,allow_nan=False)+"\n")
    (args.results/"evaluation-context.json").write_text(json.dumps(context,indent=2)+"\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=("infer","score"))
    parser.add_argument("--inputs", type=Path, required=True)
    parser.add_argument("--predictions", type=Path, required=True)
    parser.add_argument("--executable", type=Path, required=True)
    parser.add_argument("--model", type=Path)
    parser.add_argument("--truth", type=Path)
    parser.add_argument("--results", type=Path)
    parser.add_argument("--scenario")
    parser.add_argument("--case")
    parser.add_argument("--jobs", type=int, choices=(1,2,3,4), default=1)
    args = parser.parse_args()
    index, entries = selected_cases(args.inputs, args.scenario, args.case)
    if args.mode == "infer":
        if args.model is None:
            parser.error("infer requires --model")
        for method in METHODS[1:]:
            verify(args.model / method / "model.txt", index["model_hashes"][method])
        with ThreadPoolExecutor(max_workers=args.jobs) as pool:
            list(pool.map(lambda entry: infer(entry,args,index), entries))
    else:
        if args.truth is None or args.results is None:
            parser.error("score requires --truth and --results")
        if any((args.results/name).exists() for name in (
                "per-episode.json","summary.json","evaluation-context.json")):
            raise ValueError("Use a fresh score result directory; existing results are preserved")
        args.results.mkdir(parents=True,exist_ok=True)
        with ThreadPoolExecutor(max_workers=args.jobs) as pool:
            outcomes = list(pool.map(lambda entry: score(entry,args), entries))
        (args.results / "per-episode.json").write_text(json.dumps(outcomes,indent=2,allow_nan=False)+"\n")
        summarize(outcomes,args)
        print(f"Scored {len(outcomes)} held-out episodes using C++")


if __name__ == "__main__":
    main()
