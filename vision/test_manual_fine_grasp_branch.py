"""Exercise the robot's manual-grasp branch without importing camera drivers."""
import ast
import copy
import threading
import unittest
from pathlib import Path


def manual_grasp_branch():
    source=ast.parse(Path(__file__).with_name('calibration_web.py').read_text(encoding='utf-8'))
    worker=next(node for node in ast.walk(source)
                if isinstance(node,ast.FunctionDef) and node.name=='job_worker')
    branch=next(node for node in ast.walk(worker)
                if isinstance(node,ast.If) and isinstance(node.test,ast.Compare)
                and isinstance(node.test.left,ast.Name) and node.test.left.id=='action'
                and len(node.test.comparators)==1
                and isinstance(node.test.comparators[0],ast.Str)
                and getattr(node.test.comparators[0],'s',
                            getattr(node.test.comparators[0],'value',None))=='fine_grasp')
    arguments=ast.arguments(args=[ast.arg(arg=name) for name in
                          ('self','pose','value','max_lift')],vararg=None,
                          kwonlyargs=[],kw_defaults=[],kwarg=None,defaults=[])
    initial=ast.Assign(targets=[ast.Name(id='commands',ctx=ast.Store())],value=ast.List(elts=[],ctx=ast.Load()))
    function=ast.FunctionDef(name='run_branch',args=arguments,
                             body=[initial]+branch.body+[ast.Return(value=ast.Name(id='commands',ctx=ast.Load()))],
                             decorator_list=[])
    module=ast.fix_missing_locations(ast.Module(body=[function],type_ignores=[]))
    scope={'copy':copy}
    exec(compile(module,'<manual-fine-grasp>','exec'),scope)
    return scope['run_branch']


class FakePanel:
    def __init__(self):
        self.lock=threading.RLock()
        self.fine_trial=dict(id='trial',push_mm=196,yaw_deg=195.8,lift_mm=45)
        self.events=[]

    def event(self,message):
        self.events.append(message)


class ManualFineGraspBranchTests(unittest.TestCase):
    def test_manual_push_yaw_and_lift_are_kept(self):
        panel=FakePanel()
        commands=manual_grasp_branch()(panel,
            dict(push_mm=197,yaw_deg=199.1,lift_mm=36,claw='开爪'),'trial',135)
        self.assertEqual(commands,[('C',0)])
        self.assertIn('197.0 mm',panel.events[0])
        self.assertIn('36 mm',panel.events[0])

    def test_already_closed_gripper_is_not_reopened(self):
        commands=manual_grasp_branch()(FakePanel(),
            dict(push_mm=197,yaw_deg=199.1,lift_mm=36,claw='闭爪'),'trial',135)
        self.assertEqual(commands,[])

    def test_zero_lift_uses_predicted_descent(self):
        commands=manual_grasp_branch()(FakePanel(),
            dict(push_mm=197,yaw_deg=199.1,lift_mm=0,claw='开爪'),'trial',135)
        self.assertEqual(commands,[('O',0),('D',10),('D',20),('D',30),('D',40),('D',45),('C',0)])

    def test_short_manual_descent_cannot_claim_lift_verification(self):
        with self.assertRaisesRegex(ValueError,'不足20mm'):
            manual_grasp_branch()(FakePanel(),
                dict(push_mm=197,yaw_deg=199.1,lift_mm=18,claw='开爪'),'trial',135)


if __name__=='__main__':
    unittest.main()
