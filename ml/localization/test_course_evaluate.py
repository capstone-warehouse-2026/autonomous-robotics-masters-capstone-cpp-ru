"""Проверить манифест и полноту временного покрытия с тестовыми данными стандартной библиотеки и заменителем C++-программы."""
import copy
import csv
import hashlib
import json
from pathlib import Path
import subprocess
import sys
from types import SimpleNamespace
import tempfile
import unittest

import course_evaluate as course


class CourseEvaluateTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.inputs, self.truth = self.root/'inputs', self.root/'truth'
        self.predictions, self.results = self.root/'predictions', self.root/'results'
        for path in (self.inputs, self.truth, self.predictions, self.results):
            path.mkdir()
        self.executable = self.root/'fake_metrics.py'
        self.executable.write_text('''#!/usr/bin/env python3
import csv,json,os,pathlib,sys
if len(sys.argv)==10:
    events=pathlib.Path(sys.argv[2]).read_text().splitlines()
    rows=[];seen=False
    for event in events:
        kind,stamp,*_=event.split()
        seen=seen or kind=="W"
        if seen:rows.append([kind,stamp])
    with open(sys.argv[3],"w") as stream:
        out=csv.writer(stream);out.writerow(["kind","stamp"]);out.writerows(rows)
    timing=os.environ.get("G1_INFERENCE_TIMING_OUTPUT")
    if timing:pathlib.Path(timing).write_text("stamp,duration_us,accepted,fallback\\n")
    print("model status: ok")
else:
    with open(pathlib.Path(__file__).with_suffix(".calls"),"a") as stream:stream.write("called\\n")
    if sys.argv[1]=="--paired":
        print(json.dumps({"pairs":20,"A_mean_m":1.,"B_mean_m":2.,"B_minus_A_m":1.,"bootstrap_95_m":[1.,1.],"diagnostic_only":True}))
    else:print(json.dumps({"ate_rmse_m":1.,"ate_rmse_window_m":1.}))
''')
        self.executable.chmod(0o755)
        self.args = SimpleNamespace(inputs=self.inputs, truth=self.truth,
                                    predictions=self.predictions, results=self.results,
                                    executable=self.executable, case=None, scenario=None)

    def entry(self, number=0, layout='test_0'):
        case = f'episode_{number}'
        source = self.inputs/case/'observed'
        truth = self.truth/case/'observed'
        output = self.predictions/case/'observed'
        for path in (source, truth, output):
            path.mkdir(parents=True)
        files = {'map.txt': '1 1 .1 0 0 0\n0\n',
                 'events.txt': 'S 0 0\nW .02 0 0 0 0\nS .02 0\nW .04 0 0 0 0\n',
                 'ground_truth.csv': 'stamp,x,y,yaw\n.02,0,0,0\n.04,0,0,0\n'}
        hashes = {}
        for name, content in files.items():
            path = (truth if name=='ground_truth.csv' else source)/name
            path.write_text(content)
            hashes[name] = hashlib.sha256(path.read_bytes()).hexdigest()
        for method in course.METHODS:
            self.write_prediction(output/f'{method}.csv', [('W','.02'),('S','.02'),('W','.04')])
        return {'id':case, 'scenario':'nominal', 'layout':layout, 'scenario_seed':2000+number,
                'variants':{'observed':{'hashes':hashes,'initial':[0.,0.,0.]}}}

    @staticmethod
    def write_prediction(path, rows):
        with path.open('w', newline='') as stream:
            out=csv.writer(stream)
            out.writerow(['kind','stamp'])
            out.writerows(rows)

    def index(self, entries):
        manifest={'schema':1,'classical_scale':1.,
                  'model_hashes':{m:'a'*64 for m in course.METHODS[1:]},'cases':entries}
        (self.inputs/'index.json').write_text(json.dumps(manifest))
        return manifest

    @staticmethod
    def score_row(number, layout='test_0'):
        metrics={method:{'ate_rmse_m':1.} for method in course.METHODS}
        return {'id':f'episode_{number}', 'scenario':'nominal', 'layout':layout,
                'variants':{'observed':metrics},
                'input_hashes':{'observed':{'map.txt':'a'*64,'events.txt':f'{number:064x}'}}}

    def test_index_rejects_duplicate_ids_even_outside_selected_case(self):
        entry=self.entry()
        other=self.entry(1)
        self.index([entry,other,copy.deepcopy(other)])
        with self.assertRaises(ValueError):
            course.selected_cases(self.inputs,None,entry['id'])

    def test_index_rejects_unsafe_layout_scenario_and_variant(self):
        for field in ('layout','scenario','variant'):
            with self.subTest(field=field):
                entry=self.entry(number={'layout':1,'scenario':2,'variant':3}[field])
                if field=='variant':entry['variants']['../escape']=entry['variants'].pop('observed')
                else:entry[field]='../escape'
                self.index([entry])
                with self.assertRaises(ValueError):
                    course.selected_cases(self.inputs,None,None)

    def test_score_rejects_truncated_missing_duplicate_or_changed_support_before_cpp(self):
        entry=self.entry()
        path=self.predictions/entry['id']/'observed'/'B.csv'
        invalid=[[],[('W','.02')],
                 [('W','.02'),('S','.02'),('W','.04'),('W','.04')],
                 [('W','.02'),('S','.03'),('W','.04')]]
        for rows in invalid:
            with self.subTest(rows=rows):
                self.write_prediction(path,rows)
                with self.assertRaises(ValueError):
                    course.score(entry,self.args)
                self.assertFalse(self.executable.with_suffix('.calls').exists())
        path.unlink()
        with self.assertRaises(ValueError):
            course.score(entry,self.args)

    def test_score_accepts_complete_support_and_ignores_pre_wheel_scan(self):
        entry=self.entry()
        result=course.score(entry,self.args)
        self.assertEqual(result['variants']['observed']['B']['ate_rmse_m'],1.)

    def test_full_summary_rejects_underpowered_unbalanced_and_duplicate_matrix(self):
        self.args.scenario='nominal'
        valid=[self.score_row(i,'test_0' if i<10 else 'test_1') for i in range(20)]
        duplicate=copy.deepcopy(valid);duplicate[-1]['id']=duplicate[0]['id']
        unbalanced=copy.deepcopy(valid);unbalanced[-1]['layout']='test_0'
        for rows in (valid[:-1],duplicate,unbalanced):
            with self.subTest(count=len(rows)):
                with self.assertRaises(ValueError):
                    course.summarize(rows,self.args)
                self.assertFalse((self.results/'summary.json').exists())
        course.summarize(valid,self.args)
        result=json.loads((self.results/'summary.json').read_text())
        self.assertEqual(result['nominal']['primary']['pairs'],20)
        self.assertTrue((self.results/'evaluation-context.json').is_file())
        context=json.loads((self.results/'evaluation-context.json').read_text())
        self.assertFalse(context['diagnostic_only'])

    def test_unfiltered_full_summary_requires_all_five_scenarios(self):
        rows=[]
        for scenario in ('nominal','slip','low_geometry','imu_dropout','lidar_dropout'):
            for i in range(20):
                row=self.score_row(i,'test_0' if i<10 else 'test_1')
                row['id']=scenario+'_'+row['id']
                row['scenario']=scenario
                rows.append(row)
        with self.assertRaises(ValueError):
            course.summarize(rows[:80],self.args)
        self.assertFalse((self.results/'summary.json').exists())
        course.summarize(rows,self.args)
        context=json.loads((self.results/'evaluation-context.json').read_text())
        self.assertEqual(context['episodes'],100)
        self.assertEqual(len(context['matrix']),5)

    def test_summary_rejects_same_primary_input_disguised_as_different_episodes(self):
        self.args.scenario='nominal'
        rows=[self.score_row(i,'test_0' if i<10 else 'test_1') for i in range(20)]
        rows[-1]['input_hashes']=copy.deepcopy(rows[0]['input_hashes'])
        with self.assertRaises(ValueError):
            course.summarize(rows,self.args)
        self.assertFalse((self.results/'summary.json').exists())

    def test_selected_case_has_diagnostic_context_and_no_summary(self):
        self.args.case='episode_0'
        course.summarize([self.score_row(0)],self.args)
        self.assertFalse((self.results/'summary.json').exists())
        context=json.loads((self.results/'evaluation-context.json').read_text())
        self.assertTrue(context['diagnostic_only'])
        self.assertEqual(context['episodes'],1)

    def test_infer_requests_independent_timing_sidecar_for_every_method(self):
        entry=self.entry()
        # infer создаёт новый каталог оценок и не заменяет прежние результаты.
        self.args.predictions=self.root/'fresh-predictions'
        self.args.model=self.root/'models'
        course.infer(entry,self.args,self.index([entry]))
        for method in course.METHODS:
            path=self.args.predictions/entry['id']/'observed'/f'{method}-inference.csv'
            self.assertTrue(path.is_file(), f'Missing inference timing sidecar: {method}')
            self.assertEqual(path.read_text(),'stamp,duration_us,accepted,fallback\n')

    def test_case_cli_rejects_reusing_existing_score_directory_before_writing(self):
        entry=self.entry()
        self.index([entry])
        (self.results/'summary.json').write_text('previous summary\n')
        (self.results/'per-episode.json').write_text('previous episodes\n')
        result=subprocess.run([sys.executable,str(Path(course.__file__)),"score",
            "--inputs",str(self.inputs),"--truth",str(self.truth),
            "--predictions",str(self.predictions),"--results",str(self.results),
            "--executable",str(self.executable),"--case",entry['id']],capture_output=True,text=True)
        self.assertNotEqual(result.returncode,0)
        self.assertEqual((self.results/'summary.json').read_text(),'previous summary\n')
        self.assertEqual((self.results/'per-episode.json').read_text(),'previous episodes\n')
        self.assertFalse(self.executable.with_suffix('.calls').exists())


if __name__=='__main__':
    unittest.main()
