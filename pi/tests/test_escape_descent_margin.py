from unittest import TestCase
from escape_descent_margin import loss

class Margin(TestCase):
    def test_vacuum_limit(self):
        for method in ('rk4','midpoint'):
            for t,h in zip((16,16.7),loss(90,15,5500,1e-15,10,.01,method)):
                self.assertAlmostEqual(h,90*t+4.905*t*t,6)

    def test_area_and_convergence(self):
        a=loss(94,31,5500,1.225,0,.01,'rk4')
        b=loss(94,31,5500,1.225,20,.01,'rk4')
        c=loss(94,31,5500,1.225,20,.005,'midpoint')
        self.assertGreater(a[0],b[0])
        self.assertLess(b[0],b[1])
        self.assertLess(abs(c[1]-b[1]),.001)

    def test_invalid(self):
        for mass in [130,float('nan')]:
            with self.assertRaises(ValueError):loss(90,15,mass,1,0,.01,'rk4')
