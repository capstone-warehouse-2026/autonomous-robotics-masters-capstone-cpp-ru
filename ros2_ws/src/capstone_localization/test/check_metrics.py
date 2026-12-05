"""Проверить расчёты оценщика по CSV и отклонение некорректных входов."""
import csv
import json
import math
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory


def write(path, header, rows):
    with path.open("w", newline="") as out:
        writer = csv.writer(out)
        writer.writerow(header)
        writer.writerows(rows)


def main(executable):
    with TemporaryDirectory() as folder:
        regressions = []
        here = Path(folder)
        truth, predicted = here/"truth.csv", here/"replay.csv"
        stamps = [i/20 for i in range(61)]
        write(truth, ["stamp","x","y","yaw"], [(t,t,0,0) for t in stamps])
        pose = ["kind","stamp","x","y","yaw"]
        covariance = [f"p{i}{j}" for i in range(3) for j in range(3)]
        diagonal = [1 if i==j else 0 for i in range(3) for j in range(3)]
        names = pose+covariance+["latency_us"]
        rows = [["W",t,t+.1,0,0,*diagonal,1000] for t in stamps]
        write(predicted,names,rows)
        out = json.loads(subprocess.check_output([executable,truth,predicted,"500000000","1500000000"],text=True))
        assert out["samples_window"] == 20
        assert math.isclose(out["ate_rmse_window_m"],.1)
        assert math.isclose(out["nees_mean"],.01)
        assert abs(out["rpe_1s_translation_rmse_m"]) < 1e-12
        assert out["nis_mean"] is None and out["fallback_fraction"] is None
        rows[0][5] = -1
        write(predicted,names,rows)
        bad = subprocess.run([executable,truth,predicted],capture_output=True,text=True)
        assert bad.returncode != 0 and "covariance" in bad.stderr
        pairs = here/"pairs.csv"
        write(pairs,["layout","A_m","B_m"],[("l0",1,3),("l0",1,3),("l1",1,2)])
        out = json.loads(subprocess.check_output([executable,"--paired",pairs],text=True))
        if out.get("diagnostic_only") is not True:
            regressions.append("legacy paired CLI must identify diagnostic-only statistics")
        assert out["pairs"]==3 and math.isclose(out["B_minus_A_m"],1.5)
        assert all(math.isclose(x,1.5) for x in out["bootstrap_95_m"])
        estimate, reference = here/"map.txt", here/"ref.txt"
        estimate.write_text("4 1 .05 0 0 0\n100 -1 0 100\n")
        reference.write_text("4 1 .05 0 0 0\n100 100 100 0\n")
        out = json.loads(subprocess.check_output([executable,"--map",estimate,reference],text=True))
        assert math.isclose(out["occupied_iou"],1/3) and out["evaluated_cells"]==3

        # При шаге выхода 120 мс нужна интерполяция точно на момент t+1 с.
        # Постоянная ошибка скорости 10% даёт относительную ошибку траектории (RPE) 0,1 м за секунду.
        dense = [i/50 for i in range(151)]
        write(truth,["stamp","x","y","yaw"],[(t,t,0,0) for t in dense])
        stamps = [i*.12 for i in range(11)]
        write(predicted,names,[["W",t,1.1*t,0,0,*diagonal,1000] for t in stamps])
        out = json.loads(subprocess.check_output([executable,truth,predicted],text=True))
        rpe = out["rpe_1s_translation_rmse_m"]
        if rpe is None or not math.isclose(rpe,.1,abs_tol=1e-12):
            regressions.append("one-second RPE must interpolate exact target time at 120 ms cadence")

        # Редкие плохие оценки на концах интервала не доказывают непрерывную потерю локализации.
        stamps = [0,.1,.2,2.,2.1]
        write(predicted,names,[["W",t,t+.6,0,0,*diagonal,1000] for t in stamps])
        out = json.loads(subprocess.check_output([executable,truth,predicted],text=True))
        if out["loss_episodes"] != 0 or out["loss_fraction"] != 0 or out["recovery_seconds"]:
            regressions.append("sparse bad endpoints must not create continuous localization loss")

        # Подтверждённая потеря, оборванная пропуском, цензурируется справа, а не считается восстановлением.
        stamps = [i/10 for i in range(13)]+[2.,2.1]
        rows = [["W",t,t+.6,0,0,*diagonal,1000] for t in stamps]
        rows[-1][2] = 2.1
        write(predicted,names,rows)
        out = json.loads(subprocess.check_output([executable,truth,predicted],text=True))
        if (out["loss_episodes"] != 1 or out.get("loss_right_censored") != 1
                or out["recovery_seconds"] or not math.isclose(out["loss_fraction"],1.2/2.1)):
            regressions.append("qualified loss cut by output gap must be censored without recovery")

        stamps = [0,.1,1.6]
        write(predicted,names,[["W",t,1.1*t,0,0,*diagonal,1000] for t in stamps])
        out = json.loads(subprocess.check_output([executable,truth,predicted],text=True))
        assert out["rpe_1s_translation_rmse_m"] is None
        # Ровно одна секунда плохих оценок не превышает заданный порог.
        stamps = [i/10 for i in range(11)]+[1.1]
        rows = [["W",t,t+.6,0,0,*diagonal,1000] for t in stamps]
        rows[-1][2] = 1.1
        write(predicted,names,rows)
        out = json.loads(subprocess.check_output([executable,truth,predicted],text=True))
        assert out["loss_episodes"] == 0
        assert not regressions, "; ".join(regressions)


if __name__=="__main__":
    main(sys.argv[1])
