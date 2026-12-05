"""Только синтетические данные модульных тестов. Это НЕ результаты экспериментов проекта."""
import json
import os
from pathlib import Path
import tempfile
import unittest
from argparse import Namespace
from unittest import mock
import numpy as np
import pipeline as p


class PipelineTest(unittest.TestCase):
    def test_learning_history_records_every_epoch_and_selected_checkpoint(self):
        rng = np.random.default_rng(9)
        x = rng.normal(size=(60, 7)); y = np.full((60, 3), .002)
        params, info = p.fit(x[:40], y[:40], x[40:], y[40:], epochs=12)
        self.assertIn('learning_history', info)
        self.assertEqual(info['epochs_budget'], 12)
        self.assertEqual(info['epochs_completed'], 12)
        history = info['learning_history']
        self.assertEqual([row['epoch'] for row in history], list(range(1, 13)))
        self.assertTrue(all(np.isfinite(row['train_nll']) and
                            np.isfinite(row['validation_nll']) for row in history))
        selected = history[info['selected_epoch']-1]
        self.assertEqual(selected['validation_nll'], min(row['validation_nll'] for row in history))
        self.assertAlmostEqual(p.loss(x[40:], y[40:], params), selected['validation_nll'])
        self.assertAlmostEqual(p.loss(x[:40], y[:40], params), selected['train_nll'])

    def test_train_persists_learning_curve_and_measured_cost(self):
        # Воспроизведение — внешний C++-процесс; в этом небольшом синтетическом тесте
        # загрузка данных, разметка, обучение, экспорт и запись файлов остаются настоящими.
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            datasets = []
            replay_rows = []
            for name, split, count in [('train_fixture', 'train', 24),
                                       ('validation_fixture', 'validation', 12)]:
                path = root/name; path.mkdir(); datasets.append(path)
                stamps = np.arange(count)*.1
                (path/'map.txt').write_text('1 1 1 0 0 0\n0\n')
                (path/'events.txt').write_text('SYNTHETIC UNIT FIXTURE '+name+'\n')
                (path/'ground_truth.csv').write_text(
                    'stamp,x,y,yaw\n'+'\n'.join(f'{t:.17g},0,0,0' for t in stamps)+'\n')
                import hashlib
                manifest = dict(schema=1, source='recorded_rosbag', synthetic_fixture=True,
                                world=name, world_sha256=name, trajectory=name, split=split,
                                initial=[0, 0, 0], sha256={
                                    file: hashlib.sha256((path/file).read_bytes()).hexdigest()
                                    for file in ('map.txt', 'events.txt', 'ground_truth.csv')})
                (path/'manifest.json').write_text(json.dumps(manifest))
                names = ['stamp', 'mx', 'my', 'myaw']+[f'f{i}' for i in range(7)]
                rows = np.zeros(count, dtype=[('kind', 'U1')]+[(key, float) for key in names])
                rows['kind'] = 'S'; rows['stamp'] = stamps; rows['mx'] = .02
                replay_rows.append(rows)
            args = Namespace(datasets=datasets, replay=Path('external-cpp-replay'),
                             output=root/'output', epochs=5, seed=7, no_history=False)
            with mock.patch.object(p, 'replay', side_effect=replay_rows), mock.patch('builtins.print'):
                p.train(args)
            info = json.loads((args.output/'training.json').read_text())
            self.assertIn('training_cost', info)
            cost = info['training_cost']
            for field in ('data_preparation_wall_seconds', 'fit_wall_seconds', 'total_wall_seconds'):
                self.assertGreaterEqual(cost[field], 0)
            self.assertGreaterEqual(cost['total_wall_seconds'], cost['fit_wall_seconds'])
            self.assertIn('peak_memory_scope', cost)
            self.assertEqual(info['parameter_count'], 91)
            self.assertEqual(info['parameter_storage_float64_bytes'], 728)
            self.assertIn('python', info['training_environment'])
            self.assertIn('numpy', info['training_environment'])
            self.assertIn('numpy_build_config', info['training_environment'])
            self.assertEqual(info['epochs_budget'], 5)
            import csv
            with (args.output/'learning_curves.csv').open() as stream:
                rows = list(csv.DictReader(stream))
            self.assertEqual(len(rows), 5)
            self.assertEqual(rows[0]['epoch'], '1')
            self.assertAlmostEqual(float(rows[0]['train_nll']), info['learning_history'][0]['train_nll'])

    def test_old_manifest_with_pilot_sidecar_is_ineligible(self):
        contract = Path(__file__).with_name('train0_sealed_scoring_contract.json')
        captures = json.loads(contract.read_text())
        for capture in ('sealed_capture', 'rootless_repeat'):
            with self.subTest(capture=capture), tempfile.TemporaryDirectory() as directory:
                hashes = captures[capture]['sha256']
                manifest = {
                    'schema': 1, 'source': 'recorded_rosbag', 'split': 'train',
                    'ground_truth_bag_file_sha256': {
                        'renamed.db3': hashes['ground_truth/ground_truth_0.db3'],
                    },
                }
                path = Path(directory)
                (path/'manifest.json').write_text(json.dumps(manifest))
                with self.assertRaisesRegex(ValueError, 'pilot storage hashes'):
                    p.load_dataset(path)
                # Та же проверка применяется к наборам данных, перечисленным в training.json.
                with self.assertRaisesRegex(ValueError, 'pilot storage hashes'):
                    p.validate_splits([(None, manifest)])

    def test_split_leakage(self):
        a = dict(world='a', trajectory='a1', split='train')
        b = dict(world='a', trajectory='b1', split='test')
        with self.assertRaises(ValueError): p.validate_splits([(None, a), (None, b)])
        b['world'] = 'b'; p.validate_splits([(None, a), (None, b)])

    def test_training_and_export(self):
        rng = np.random.default_rng(9)
        x = rng.normal(size=(60, 7)); y = np.full((60, 3), .002)
        params, info = p.fit(x[:40], y[:40], x[40:], y[40:], epochs=80)
        v, _, _, _ = p.forward(x, params)
        self.assertTrue(np.all(np.isfinite(v)))
        self.assertTrue(np.all((v >= p.LOW) & (v <= p.HIGH)))
        self.assertTrue(np.isfinite(info['validation_nll']))
        with tempfile.TemporaryDirectory() as d:
            path = Path(d)/'model.txt';p.export_model(path, params)
            values = path.read_text().split();self.assertEqual(len(values), 92)
            raw = np.array(list(map(float, values[1:])))
            h = raw[:64].reshape(8, 8);out = raw[64:].reshape(3, 9)
            reconstructed = [h[:, :7].T, h[:, 7], out[:, :8].T, out[:, 8]]
            np.testing.assert_allclose(p.forward(x, reconstructed)[0], v)

    def test_ablation(self):
        rng = np.random.default_rng(3);x = rng.normal(size=(40, 7));y = np.full((40, 3), .003)
        params, _ = p.fit(x[:25], y[:25], x[25:], y[25:], epochs=10, no_history=True)
        np.testing.assert_equal(params[0][6], 0)

    def test_truth_wrap_and_gap(self):
        with tempfile.TemporaryDirectory() as d:
            path = Path(d)
            (path/'ground_truth.csv').write_text('stamp,x,y,yaw\n0,0,0,3.13\n0.1,1,0,-3.13\n1,2,0,0\n')
            poses, valid = p.truth_at(path, np.array([.05, .5]))
            self.assertAlmostEqual(abs(poses[0, 2]), np.pi)
            np.testing.assert_equal(valid, [True, False])

    def test_metrics_known_error(self):
        with tempfile.TemporaryDirectory() as d:
            path = Path(d); t = np.arange(31)*.1
            (path/'ground_truth.csv').write_text('stamp,x,y,yaw\n'+'\n'.join(f'{v:.17g},{v:.17g},0,0' for v in t)+'\n')
            names = ['stamp','x','y','yaw']+[f'p{i}{j}' for i in range(3) for j in range(3)]+['mx','nis','accepted','fallback','latency_us']
            rows = np.zeros(len(t), dtype=[('kind','U1')]+[(n, float) for n in names]);rows['kind']='W';rows['stamp']=t;rows['x']=t+.1
            for i in range(3): rows[f'p{i}{i}']=.01
            result = p.metrics((path, {}), rows)
            self.assertAlmostEqual(result['ate_rmse_m'], .1)
            self.assertAlmostEqual(result['nees_mean'], 1.)
            self.assertLess(result['rpe_1s_translation_rmse_m'], 1e-12)
            rows['x']=t+.6; result=p.metrics((path, {}), rows)
            self.assertEqual(result['loss_episodes'],1)
            self.assertAlmostEqual(result['loss_fraction'],1.)
            self.assertTrue(result['unrecovered_at_end'])

    @unittest.skipUnless(os.environ.get('G1_REPLAY'), 'Set G1_REPLAY to test C++ inference parity')
    def test_cpp_replay_inference_parity(self):
        with tempfile.TemporaryDirectory() as d:
            root = Path(d);cells = np.zeros((20, 30), dtype=int)
            cells[[0, -1], :] = 100;cells[:, [0, -1]] = 100
            (root/'map.txt').write_text('30 20 .1 0 0 0\n'+' '.join(map(str, cells.ravel())))
            angle = np.arange(360)*2*np.pi/360;c, s = np.cos(angle), np.sin(angle)
            radius = np.minimum(1.4/np.maximum(abs(c), 1e-10), .9/np.maximum(abs(s), 1e-10))
            xy = np.column_stack([radius*c, radius*s])
            (root/'events.txt').write_text('W 0 0 0 0 0\nS 0 360 '+' '.join(map(str, xy.ravel()))+'\n')
            rng = np.random.default_rng(4)
            params = [rng.normal(0, .001, (7, 8)), np.zeros(8), rng.normal(0, .1, (8, 3)), np.full(3, -5.)]
            p.export_model(root/'model.txt', params)
            rows = p.replay(Path(os.environ['G1_REPLAY']), (root, {'initial':[1.54, 1.03, .02]}), root/'out.csv', 'learned', root/'model.txt')
            scan = rows[rows['kind'] == 'S'];self.assertEqual(len(scan), 1)
            self.assertEqual(scan['fallback'][0], 0)
            x = np.column_stack([scan[f'f{i}'] for i in range(7)])
            expected = p.forward(x, params)[0]
            actual = np.column_stack([scan[k] for k in ('rx', 'ry', 'ryaw')])
            np.testing.assert_allclose(actual, expected, rtol=1e-6)
            self.assertEqual(scan['accepted'][0], 1)

if __name__ == '__main__': unittest.main()
