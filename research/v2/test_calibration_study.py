import sys
from pathlib import Path
import unittest
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'scripts'))
from v2_calibration_study import evaluate, pairs

class TestCalibrationStudy(unittest.TestCase):
    def test_refused_excluded(self):
        rows=[dict(method='C_fixed_model',mode='closed_loop',attempted='0',est_success='.5',success='0',shadow_success='1')]
        self.assertEqual(len(pairs(rows,'closed_loop')[0]),0)
    def test_single_class_no_fit(self):
        rows=[dict(method='C_fixed_model',mode='closed_loop',attempted='1',est_success='.9',success='1',level='nominal') for _ in range(25)]
        self.assertTrue(evaluate(rows,rows,'closed_loop')['fit_status'].startswith('not_fit'))
    def test_calibration_fit(self):
        rows=[dict(method='C_fixed_model',mode='closed_loop',attempted='1',est_success=str(.85+i%2*.1),success=str(i%2),level='nominal') for i in range(40)]
        result=evaluate(rows[:20],rows[20:],'closed_loop')
        self.assertEqual(result['fit_status'],'fit_development_only')
        self.assertEqual(result['heldout_calibrated']['n'],20)
