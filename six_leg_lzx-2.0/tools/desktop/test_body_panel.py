"""The first body dataset is 20/0.5; changing it cannot reuse an arm token."""
import json
import math
import unittest
from PySide6.QtWidgets import QApplication
from body_panel import BodyPanel
from whole_body_motion import BodyPlan,JOINTS,body_settings,DEFAULT_BODY


def profile():
    rows=[]
    for n in JOINTS:
        lo,hi={'coxa':(-50,50),'femur':(-90,10),'tibia':(0,130)}[n.split('_')[1]]
        rows.append({'joint':n,'operating_limits':{'position_min_rad':math.radians(lo),'position_max_rad':math.radians(hi)}})
    return {'profile':{'allowed_control_modes':['whole_body'],'whole_body':{}},'motors':rows}


class BodyPanelTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):cls.app=QApplication.instance() or QApplication([])
    def test_default_reference_preview_uses_original_dataset_and_has_no_execution_token(self):
        p=BodyPanel(JOINTS);calls=[];p.request.connect(lambda op,data:calls.append((op,data)))
        p.prepare();self.assertEqual(calls[0][0],'body_session_preview')
        self.assertEqual(calls[0][1]['settings']['gain_profile'],'original_20_05')
        plan=BodyPlan(profile(),[0.]*18,p.settings())
        p.show_session_result('body_session_preview',json.dumps({'preview_only':True,'plan':plan.to_dict()}))
        self.assertEqual(plan.kp,[20.]*18);self.assertEqual(plan.kd,[.5]*18)
        self.assertIsNone(p.prepared);self.assertFalse(p.start_button.isEnabled());p.close()

    def test_four_direction_selection_only_changes_settings_and_invalidates_token(self):
        p=BodyPanel(JOINTS);calls=[];p.request.connect(lambda op,data:calls.append(op))
        self.assertFalse(p.direction.isEnabled());p.operation.setCurrentIndex(1)
        self.assertTrue(p.direction.isEnabled());self.assertEqual(p.speed.minimum(),0.)
        for direction in ('backward','left','right','forward'):
            p.prepared={'prepared_id':'old','signature':p.settings_signature()}
            p.direction.setCurrentIndex(p.direction.findData(direction))
            self.assertEqual(p.settings()['direction'],direction);self.assertIsNone(p.prepared)
            self.assertFalse(p.start_button.isEnabled())
        self.assertEqual(calls,[]);p.close()

    def test_running_session_restores_direction_and_locks_selector(self):
        from test_motor_panel import snapshot
        p=BodyPanel(JOINTS);r=json.loads(snapshot());settings=body_settings({'operation':'stand_walk','direction':'left'})
        r['motion_capabilities']={'whole_body_supported':True,'whole_body_limits':DEFAULT_BODY}
        r['session']={'mode':'whole_body','run_id':'walking-test','active':True,'phase':'moving','stage':'walking',
            'estop':False,'estop_fresh':True,'elapsed_sec':2.,'duration_sec':20.,
            'plan':{'settings':settings,'target_deg':[0.,-35.,110.]*6}}
        p.show_snapshot(json.dumps(r),force=True)
        self.assertEqual(p.direction.currentData(),'left');self.assertFalse(p.direction.isEnabled())
        self.assertIn('左移',p.action_result.text());p.close()
    def test_manual_gain_switch_clears_preflight_and_never_sends_an_action(self):
        p=BodyPanel(JOINTS);calls=[];p.request.connect(lambda op,data:calls.append(op))
        p.prepared={'prepared_id':'old','signature':p.settings_signature()};p.gains.setCurrentIndex(1)
        self.assertEqual(p.settings()['gain_profile'],'simulation_reference')
        self.assertIsNone(p.prepared);self.assertEqual(calls,[]);self.assertFalse(p.start_button.isEnabled());p.close()
    def test_session_receipt_must_match_selected_dataset(self):
        p=BodyPanel(JOINTS);plan=BodyPlan(profile(),[0.]*18,{'gain_profile':'simulation_reference'})
        with self.assertRaisesRegex(ValueError,'参数不一致'):p.show_session_result('body_session_prepare',json.dumps({'plan':plan.to_dict()}))
        p.close()


if __name__=='__main__':unittest.main()
