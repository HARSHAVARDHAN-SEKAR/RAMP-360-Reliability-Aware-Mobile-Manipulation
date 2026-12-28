import sys
from pathlib import Path
import unittest
import tempfile
import csv
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'scripts'))
from v2_regime_calibration import evaluate
from v2_view_ablation_report import load_rows, summarize

class Batch3Tests(unittest.TestCase):
    def test_conditioned_calibration(self):
        def make(n):
            return [dict(method='C_fixed_model',mode='closed_loop',attempted='1',est_success='.95',success=str(int(i%10<k)),level=level) for level,k in [('nominal',9),('severe',3)] for i in range(n)]
        r=evaluate(make(50),make(40))
        self.assertLess(r['overall']['conditioned']['brier'],r['overall']['pooled']['brier'])
        self.assertEqual(r['overall']['raw']['n'],80)
    def test_unseen_regime(self):
        r=[dict(method='C_fixed_model',mode='closed_loop',attempted='1',est_success='.9',success=str(i%2),level='nominal') for i in range(30)]
        with self.assertRaises(ValueError): evaluate(r,[dict(x,level='unknown') for x in r])
    def test_view_trial_validation(self):
        with tempfile.TemporaryDirectory() as d:
            p=Path(d); row=dict(scenario='demo_open',seed='11',method='robust',recovery='recover',fault='stale_prior',outcome='success',n_relooks='1',n_replans='0',recovery_s='4',mission_s='80')
            with (p/'mission.csv').open('w',newline='') as f:
                w=csv.DictWriter(f,fieldnames=row);w.writeheader();w.writerow(row)
            (p/'demo_open_robust_recover_stale_prior_11.log').write_text('V2_VIEW selection=active score=1\nMISSION RESULT: success\n')
            a=load_rows(p/'mission.csv',{('demo_open','11')})
            self.assertEqual(summarize(a,p)['trials_with_active_selection'],1)
            with self.assertRaises(ValueError):load_rows(p/'mission.csv',{('demo_open','11'),('demo_clutter','11')})
