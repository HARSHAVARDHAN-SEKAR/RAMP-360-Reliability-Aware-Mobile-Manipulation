import unittest
import numpy as np
from risk_models import AdaptiveResidual, LogisticCalibration, calibration_metrics, expected_information_gain, select_view

class TestRiskModels(unittest.TestCase):
    def test_bias_adapts(self):
        m=AdaptiveResidual(np.array([-.084,0.]),np.eye(2)*.03**2,.15)
        for _ in range(100): m.update([-.15,.02])
        np.testing.assert_allclose(m.mean,[-.15,.02],atol=1e-5)
        self.assertTrue((np.linalg.eigvalsh(m.covariance)>=0).all())
    def test_measurement_noise_correction(self):
        m=AdaptiveResidual(np.zeros(2),np.eye(2),.2)
        m.update([0.,0.],np.eye(2)*100)
        self.assertTrue((np.linalg.eigvalsh(m.covariance)>0).all())
    def test_no_single_class_calibration(self):
        with self.assertRaises(ValueError): LogisticCalibration().fit([.9,.8],[1,1])
    def test_calibration_monotone(self):
        p=[.05,.15,.25,.35,.65,.75,.85,.95]; y=[0,0,0,0,1,1,1,1]
        pred=LogisticCalibration().fit(p,y).predict(p)
        self.assertTrue((np.diff(pred)>=0).all())
        self.assertLess(calibration_metrics(pred,y)['brier'],calibration_metrics(p,y)['brier'])
    def test_metrics_and_edge_bins(self):
        x=calibration_metrics([0,.5,1],[0,1,1],2)
        self.assertAlmostEqual(x['brier'],1/12)
        self.assertEqual(sum(b['count'] for b in x['bins']),3)
    def test_information_gain(self):
        self.assertAlmostEqual(expected_information_gain([[1]],[[1]],[[1]]),.5*np.log(2))
        self.assertGreater(expected_information_gain([[1]],[[1]],[[.1]]),expected_information_gain([[1]],[[1]],[[1]]))
    def test_feasibility_and_view_selection(self):
        c=lambda i,r,feasible:dict(id=i,visibility=1,time_s=2,H=[[1]],R=[[r]],feasible=feasible)
        self.assertEqual(select_view([[1]],[c('bad',.001,False),c('better',.1,True),c('worse',1,True)]),'better')
        self.assertIsNone(select_view([[1]],[c('bad',.001,False)]))
if __name__=='__main__': unittest.main()
