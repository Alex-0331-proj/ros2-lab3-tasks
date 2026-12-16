import unittest
from simulate import simulate, metrics

class ControlTests(unittest.TestCase):
  def test_initial_and_final(self):
    values=simulate()
    self.assertEqual(values[0]['x'],0)
    self.assertEqual(values[0]['v'],0)
    self.assertLess(abs(values[-1]['x']-.05),.00001)
  def test_acceleration_bound(self):
    for act,fb,com in ((0.,0.,False),(.1,.05,False),(.1,.05,True)):
      rs=simulate(actuation_delay=act,feedback_delay=fb,compensate=com)
      for a,b in zip(rs,rs[1:]):
        self.assertLessEqual(abs(b['v']-a['v']),.5*.05+1e-9)
  def test_predictor_reduces_overshoot_at_selected_parameters(self):
    no=metrics(simulate(actuation_delay=.1,feedback_delay=.05,compensate=False))
    comp=metrics(simulate(actuation_delay=.1,feedback_delay=.05,compensate=True))
    self.assertLess(comp['overshoot_pct'],no['overshoot_pct'])
  def test_input_validation(self):
    with self.assertRaises(ValueError):simulate(actuation_delay=.11)

if __name__=='__main__':unittest.main()
