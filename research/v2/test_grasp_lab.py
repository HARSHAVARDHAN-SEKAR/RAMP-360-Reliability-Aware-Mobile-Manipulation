import sys
import unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'experiments/v2/grasp_physics'))
from make_world import generate
from evaluate import evaluate

class GraspLabTests(unittest.TestCase):
    def test_world_free_payload_and_joint_limits(self):
        w=generate(.2,1.0)
        self.assertEqual(len(w.findall('.//model[@name="target_box"]')),1)
        self.assertFalse(w.findall('.//plugin[@name="gz::sim::systems::DetachableJoint"]'))
        self.assertEqual(len(w.findall('.//sensor[@type="contact"]')),2)
        self.assertEqual(len(w.findall('.//joint[@type="prismatic"]')),3)
        self.assertEqual(float(w.find('.//model[@name="target_box"]/link/inertial/mass').text),.2)
    def test_invalid_config(self):
        with self.assertRaises(ValueError): generate(float('nan'))
        with self.assertRaises(ValueError): generate(mu=-1)
    def sample(self,rise=.15,contact=True):
        rows=[]
        for phase,n in [('settle',40),('hold',50)]:
            for i in range(n): rows.append(dict(phase=phase,elapsed_s=i*.05,lift_m=0 if phase=='settle' else .15,object_z_m=.15+(rise if phase=='hold' else 0),joint_fresh=True,gt_fresh=True,bilateral=contact))
        return rows
    def test_stable(self): self.assertEqual(evaluate(self.sample(),True)['outcome'],'stable_lift')
    def test_drop(self): self.assertEqual(evaluate(self.sample(0),True)['outcome'],'unstable_or_dropped')
    def test_contact_loss(self): self.assertEqual(evaluate(self.sample(contact=False),True)['outcome'],'unstable_or_dropped')
    def test_refusal(self): self.assertEqual(evaluate(self.sample(),False)['outcome'],'contact_gate_refused')
    def test_missing_telemetry(self):
        r=self.sample(); r[-1]['gt_fresh']=False
        self.assertEqual(evaluate(r,True)['outcome'],'invalid_telemetry')
    def test_no_lift(self):
        r=self.sample(); [x.update(lift_m=0) for x in r]
        self.assertEqual(evaluate(r,True)['outcome'],'lift_not_reached')
if __name__=='__main__': unittest.main()
