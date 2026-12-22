"""Checks for preview-only behavior and shared GUI ownership of leg sessions."""
import json
import unittest
import test_motor_panel as base
from test_motor_panel import snapshot,NAMES
from leg_panel import LegPanel


def plan_for(panel):
    q=[w.value() for w in panel.start_fields];start=[.3,.3,-.05]
    outbound=[v+d*.001 for v,d in zip(start,panel.settings()['offset_mm'])]
    return {'mode':'single_leg','leg':panel.leg.currentText(),'settings':panel.settings(),
        'start_deg':q,'joints':[panel.leg.currentText()+'_'+k+'_joint' for k in ('coxa','femur','tibia')],
        'joint_ranges_deg':{panel.leg.currentText()+'_'+k+'_joint':[v,v+.1] for k,v in zip(('coxa','femur','tibia'),q)},
        'max_ik_error_m':1e-8,'foot_start_m':start,'foot_outbound_m':outbound,'foot_end_m':start,
        'preview':[{'t':t,'q':q,'foot_m':p} for t,p in ((0,start),(3,outbound),(6,start))]}


def feet_snapshot(leg='lf',run_id='run-one'):
    data=json.loads(snapshot());data['motion_capabilities']={'single_leg_supported':True,'single_leg_test_legs':['lf','lm','lr','rf','rm','rr']}
    data['session']={'run_id':run_id,'active':False,'estop':False,'estop_fresh':True,'ready':True}
    data['foot_feedback']={'frame':'base_link','feet':{leg:{'position_m':[.301,.298,-.047],'age_ms':10.,
        'feedback_age_ms_at_sample':5.,'reference_m':[.3,.3,-.05],'reference_run_id':run_id}},'error':None}
    return data


class LegPanelTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        from PySide6.QtWidgets import QApplication
        cls.app=QApplication.instance() or QApplication([])

    def test_default_preview_cannot_supply_an_execution_token(self):
        p=LegPanel(NAMES);requests=[];p.request.connect(lambda op,data:requests.append((op,data)))
        p.prepare()
        self.assertEqual(requests[0][0],'leg_session_preview')
        self.assertEqual(requests[0][1]['start_deg'],[0.,-15.,30.])
        self.assertIsNone(p.prepared)
        self.assertFalse(p.execute.isEnabled())
        p.close()

    def test_round_trip_displays_outbound_angles_separately_from_return_angles(self):
        p=LegPanel(NAMES);plan=plan_for(p)
        plan.update(outbound_deg=[-1.,-18.,40.],end_deg=[0.,-15.,30.])
        p.show_session_result('leg_session_preview',json.dumps({'plan':plan}))
        self.assertEqual([p.solution_table.item(i,2).text() for i in range(3)],['-1.000','-18.000','40.000'])
        self.assertEqual([p.solution_table.item(i,3).text() for i in range(3)],['0.000','-15.000','30.000'])
        self.assertFalse(p.execute.isEnabled());self.assertIsNone(p.prepared)
        p.offset[0].setValue(5.)
        self.assertEqual(p.solution_table.item(2,2).text(),'—');p.close()

    def test_failed_plan_shows_all_motor_angles_but_cannot_arm(self):
        p=LegPanel(NAMES);p.mode.setCurrentIndex(1);plan=plan_for(p)
        diag={**plan,'complete':True,'start_deg':[1.65,-.404,-2.328],
            'outbound_deg':[-.231,18.112,-28.86],'end_deg':[1.65,-.404,-2.328],
            'motor_limits_deg':{n:v for n,v in zip(plan['joints'],[[-50,50],[-90,10],[-10,130]])},
            'joint_ranges_deg':{n:v for n,v in zip(plan['joints'],[[-.231,1.65],[-.404,18.112],[-28.86,-2.328]])}}
        p.prepared={'prepared_id':'stale'}
        p.show_session_result('leg_session_prepare',json.dumps({'planning_failed':True,'diagnostics':diag,'error':'lf_tibia_joint -10.105° < -10°'}))
        self.assertEqual(p.solution_table.item(2,2).text(),'-28.860')
        self.assertEqual([w.value() for w in p.start_fields],[1.65,-.404,-2.328])
        self.assertEqual(p.solution_table.item(1,5).text(),'轨迹超限')
        self.assertIn('不可执行',p.solution_title.text());self.assertIsNone(p.prepared);self.assertFalse(p.execute.isEnabled())
        self.assertIsNone(p.plan_data);self.assertEqual(p.plot.preview,[])
        p.clear_feedback('disconnected');self.assertEqual(p.solution_table.item(2,2).text(),'—');p.close()

    def test_incomplete_ik_does_not_invent_endpoint_angles(self):
        p=LegPanel(NAMES);diag={**plan_for(p),'complete':False,'outbound_deg':None,'end_deg':None}
        p.show_session_result('leg_session_preview',json.dumps({'planning_failed':True,'diagnostics':diag,'error':'IK未完成'}))
        self.assertEqual(p.solution_table.item(0,2).text(),'—');self.assertEqual(p.solution_table.item(0,3).text(),'—')
        self.assertIn('未算到',p.solution_title.text());self.assertFalse(p.execute.isEnabled());p.close()

    def test_singular_failure_displays_stop_angles_and_numeric_reason(self):
        p=LegPanel(NAMES);diag={**plan_for(p),'complete':False,'outbound_deg':None,'end_deg':None,
            'sample_intervals':400,'failure':{'reason':'singularity','sample':30,'time_sec':.225,
                'motor_deg':[1.654,-1.2,-1.],'condition_number':1200.,'condition_limit':1000.,'target_foot_m':[.378,.361,-.024]},
            'last_valid':{'t':.2175,'q':[1.653,-1.1,-1.15]},
            'endpoint_attempt':{'converged':False,'motor_deg':[2.,-2.,0.],'position_error_m':.015,'target_foot_m':[.381,.379,-.01]}}
        p.show_session_result('leg_session_preview',json.dumps({'planning_failed':True,'diagnostics':diag,'error':'singular'}))
        self.assertEqual([p.solution_table.item(i,6).text() for i in range(3)],['1.654','-1.200','-1.000'])
        self.assertEqual(p.solution_table.item(0,2).text(),'—');self.assertEqual(p.solution_table.item(0,5).text(),'奇异停止')
        self.assertIn('1200.0 > 1000',p.failure_note.text());self.assertIn('15.000 mm',p.failure_note.text())
        self.assertIn('上一可解',p.failure_note.text());self.assertIsNone(p.prepared);self.assertFalse(p.execute.isEnabled())
        p.offset[0].setValue(8.);self.assertEqual(p.solution_table.item(0,6).text(),'—');self.assertTrue(p.failure_note.isHidden());p.close()

    def test_independent_endpoint_solution_never_arms_a_failed_path(self):
        p=LegPanel(NAMES);diag={**plan_for(p),'complete':False,'outbound_deg':None,'end_deg':None,
            'failure':{'reason':'singularity','motor_deg':[1.,-1.,0.]},
            'endpoint_attempt':{'converged':True,'motor_deg':[2.,-20.,40.],'position_error_m':1e-8}}
        p.show_session_result('leg_session_preview',json.dumps({'planning_failed':True,'diagnostics':diag,'error':'path singular'}))
        self.assertEqual(p.solution_table.item(2,2).text(),'40.000')
        self.assertIn('独立解',p.solution_table.horizontalHeaderItem(2).text())
        self.assertIn('路径仍未通过',p.solution_title.text());self.assertFalse(p.execute.isEnabled());self.assertIsNone(p.prepared);p.close()

    def test_offset_editors_allow_positive_and_negative_100mm_without_arming(self):
        p=LegPanel(NAMES)
        for w in p.offset:
            self.assertEqual((w.minimum(),w.maximum()),(-100.,100.))
            w.setValue(-100.);self.assertEqual(w.value(),-100.)
            w.setValue(100.);self.assertEqual(w.value(),100.)
        self.assertIsNone(p.prepared);self.assertFalse(p.execute.isEnabled());p.close()

    def test_group_snapshot_does_not_get_parsed_as_a_single_motor_plan(self):
        from motor_panel import MotorPanel
        p=MotorPanel(NAMES);p.timer.stop()
        data=base.PanelTests.real_snapshot();data['session'].update(mode='single_leg',active=True,leg='lf',joint=None,
            plan={'mode':'single_leg'},joints=NAMES[:3],phase='moving')
        p.show_snapshot(json.dumps(data));p.select_table_row(1,0)
        self.assertTrue(p.hardware_running);self.assertIsNone(p.hardware_plan)
        p.close()

    def test_preview_xyz_is_in_mm_and_does_not_compare_with_actual_pose(self):
        p=LegPanel(NAMES);p.show_snapshot(json.dumps(feet_snapshot()))
        p.show_session_result('leg_session_preview',json.dumps({'plan':plan_for(p)}))
        self.assertEqual(p.coordinates.item(0,1).text(),'300.000')
        self.assertEqual(p.coordinates.item(1,1).text(),'303.000')
        self.assertEqual(p.coordinates.item(3,1).text(),'301.000')
        self.assertEqual(p.coordinates.item(5,1).text(),'—')
        self.assertIsNone(p.prepared);p.close()

    def test_live_coordinate_cards_update_without_requesting_a_preview(self):
        p=LegPanel(NAMES);data=feet_snapshot();p.show_snapshot(json.dumps(data),force=True)
        self.assertEqual([v.text() for v in p.current_foot.values],['301.000','298.000','-47.000'])
        self.assertEqual([v.text() for v in p.target_foot.values],['304.000','295.000','-44.000'])
        self.assertIn('候选',p.target_foot.title.text());self.assertIn('尚未通过',p.target_foot.detail.text())
        data['foot_feedback']['feet']['lf']['position_m']=[.302,.299,-.046]
        p.show_snapshot(json.dumps(data),force=True)
        self.assertEqual(p.current_foot.values[0].text(),'302.000');self.assertEqual(p.target_foot.values[0].text(),'305.000')
        p.offset[0].setValue(10.)
        self.assertEqual(p.target_foot.values[0].text(),'312.000');self.assertIsNone(p.prepared);p.close()

    def test_new_fk_values_update_even_when_joint_table_render_is_throttled(self):
        p=LegPanel(NAMES);data=feet_snapshot();p.show_snapshot(json.dumps(data),force=True)
        previous_table_render=p.last_render
        data['foot_feedback']['feet']['lf']['position_m']=[.302,.299,-.046]
        p.show_snapshot(json.dumps(data),force=False)
        self.assertEqual(p.last_render,previous_table_render)
        self.assertEqual(p.current_foot.values[0].text(),'302.000')
        self.assertEqual(p.target_foot.values[0].text(),'305.000');p.close()

    def test_preflight_locks_target_instead_of_chasing_current_feedback(self):
        p=LegPanel(NAMES);p.mode.setCurrentIndex(1);data=feet_snapshot();p.show_snapshot(json.dumps(data),force=True)
        p.show_session_result('leg_session_prepare',json.dumps({'plan':plan_for(p),'prepared_id':'token','expires_in_sec':20.}))
        target=[v.text() for v in p.target_foot.values]
        data['foot_feedback']['feet']['lf']['position_m']=[.302,.299,-.046]
        p.show_snapshot(json.dumps(data),force=True)
        self.assertEqual(p.current_foot.values[0].text(),'302.000')
        self.assertEqual([v.text() for v in p.target_foot.values],target)
        self.assertIn('目标锁定',p.target_foot.detail.text());p.close()

    def test_reference_preview_source_and_one_way_end_are_explicit(self):
        p=LegPanel(NAMES);p.show_snapshot(json.dumps(feet_snapshot()),force=True)
        p.show_session_result('leg_session_preview',json.dumps({'plan':plan_for(p)}))
        self.assertIn('参考预览',p.target_foot.title.text());self.assertIn('手动参考角度',p.target_foot.detail.text())
        p.back.setChecked(False)
        self.assertIn('单程结束',p.end_position.text());self.assertIn('304.000',p.end_position.text());p.close()

    def test_stale_or_disconnected_coordinates_clear_the_prominent_cards(self):
        p=LegPanel(NAMES);data=feet_snapshot();p.show_snapshot(json.dumps(data),force=True)
        data['foot_feedback']['feet']['lf']['age_ms']=1500.
        p.show_snapshot(json.dumps(data),force=True)
        self.assertEqual(p.current_foot.values[0].text(),'—');self.assertEqual(p.target_foot.values[0].text(),'—')
        self.assertIn('无有效实时坐标',p.current_foot.detail.text())
        p.clear_feedback('disconnected');self.assertEqual(p.current_foot.values[0].text(),'—');p.close()

    def test_coordinate_cards_are_above_the_fold_on_a_small_window(self):
        p=LegPanel(NAMES);p.resize(1000,580);p.show();self.app.processEvents()
        self.assertFalse(p.coordinates.isVisible())
        self.assertLess(p.current_foot.mapTo(p,p.current_foot.rect().bottomRight()).y(),p.height())
        self.assertLess(p.target_foot.mapTo(p,p.target_foot.rect().bottomRight()).x(),p.width())
        p.close()

    def test_six_leg_selection_invalidates_token_and_retains_each_legs_edits(self):
        p=LegPanel(NAMES);self.assertEqual([p.leg.itemText(i) for i in range(p.leg.count())],['lf','lm','lr','rf','rm','rr'])
        p.offset[0].setValue(2.);p.prepared={'prepared_id':'stale'};p.plan_data=plan_for(p)
        for leg in ('lm','lr','rf','rm','rr'):
            p.leg.setCurrentText(leg)
            self.assertEqual(p.settings()['leg'],leg);self.assertIsNone(p.prepared);self.assertIsNone(p.plan_data)
            self.assertEqual(p.coordinates.item(0,1).text(),'—');self.assertFalse(p.execute.isEnabled())
        p.leg.setCurrentText('lf');self.assertEqual(p.offset[0].value(),2.);p.close()

    def test_running_reference_only_matches_the_same_run_and_leg(self):
        p=LegPanel(NAMES);p.mode.setCurrentIndex(1)
        p.show_session_result('leg_session_start',json.dumps({'run_id':'run-one','plan':plan_for(p)}))
        data=feet_snapshot();p.show_snapshot(json.dumps(data),force=True)
        self.assertEqual(p.coordinates.item(5,1).text(),'1.000')
        self.assertEqual(p.coordinates.item(5,2).text(),'-2.000')
        self.assertIn('3.742 mm',p.coordinate_note.text())
        data['foot_feedback']['feet']['lf']['reference_run_id']='different'
        p.show_snapshot(json.dumps(data),force=True);self.assertEqual(p.coordinates.item(5,1).text(),'—')
        data['foot_feedback']['feet']['lf']['age_ms']=1500.
        p.show_snapshot(json.dumps(data),force=True);self.assertEqual(p.coordinates.item(3,1).text(),'—');p.close()

    def test_reconnecting_view_follows_the_running_leg_and_cannot_switch_it(self):
        p=LegPanel(NAMES);p.leg.setCurrentText('rr');plan=plan_for(p);p.leg.setCurrentText('lf')
        data=feet_snapshot('rr');data['session'].update(mode='single_leg',leg='rr',active=True,plan=plan,phase='moving',elapsed_sec=1.,duration_sec=6.)
        p.show_snapshot(json.dumps(data),force=True)
        self.assertEqual(p.leg.currentText(),'rr');self.assertFalse(p.leg.isEnabled())
        self.assertEqual(p.coordinates.item(0,1).text(),'300.000');p.close()

    def test_disconnect_clears_live_xyz_and_copying_feedback_never_enables(self):
        p=LegPanel(NAMES);p.leg.setCurrentText('rm');data=feet_snapshot('rm')
        data['joints'][12]['position_deg']=4.;p.show_snapshot(json.dumps(data),force=True)
        requests=[];p.request.connect(lambda op,data:requests.append(op));p.fill_current_start()
        self.assertEqual(p.start_fields[0].value(),4.);self.assertEqual(requests,[])
        p.clear_feedback('disconnected');self.assertEqual(p.coordinates.item(3,1).text(),'—');p.close()


class LegDesktopTests(base.DesktopPriorityTests):
    def test_close_requests_urgent_stop_before_first_leg_motor_snapshot(self):
        w=self.window;w.leg_panel.session={'active':True}
        self.assertFalse(w.motor_panel.hardware_running)
        w.close();self.spin_until(lambda:'software_estop_stop' in self.urgent.calls)

    def test_leg_tab_polls_motor_backend_and_routes_preview(self):
        w=self.window;w.tabs.setCurrentWidget(w.leg_panel)
        self.spin_until(lambda:'motor_snapshot' in self.normal.calls)
        w.dispatch('leg_session_preview',{'settings':w.leg_panel.settings(),'start_deg':[0,-15,30]})
        self.normal.result.emit('motor_snapshot',snapshot(),'',True)
        self.spin_until(lambda:'leg_session_preview' in self.normal.calls)
        self.assertIn('IK',w.leg_panel.action_result.text())

    def test_leg_tab_keeps_shared_urgent_stop(self):
        w=self.window;w.tabs.setCurrentWidget(w.leg_panel)
        w.leg_panel.stop.click()
        self.spin_until(lambda:'software_estop_stop' in self.urgent.calls)
        self.assertIsNone(w.leg_panel.prepared)
        self.assertFalse(w.leg_panel.execute.isEnabled())
