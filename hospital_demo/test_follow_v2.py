import unittest
import math
from follow_v2 import GapPID,direct_command,candidate_goals,path_safe,route_command,segment_distance,yield_clearance,walker_has_passed,retreat_segment_safe,route_safe,forward_away,AutoResume,FollowController


class FollowTests(unittest.TestCase):
    def test_near_stop(self):
        self.assertEqual(direct_command((0,0,0),(1.02,0,0,0),1.1,.1,GapPID())[:2],(0.,0.))
    def test_far_stop(self):
        self.assertEqual(direct_command((0,0,0),(5.1,0,0,0),1.1,.1,GapPID())[2],'target_too_far')
    def test_speed_cap(self):
        self.assertLessEqual(direct_command((0,0,0),(4,0,.25,0),1.1,.1,GapPID())[0],.45)
    def test_approach_brake(self):
        v=direct_command((0,0,0),(1.06,0,.25,0),1.1,.1,GapPID())[0]
        self.assertLessEqual(v,math.sqrt(2*.30*.0100001))
    def test_align(self):
        v,w,_=direct_command((0,0,0),(0,2,.25,0),1.1,.1,GapPID())
        self.assertEqual(v,0.); self.assertGreater(w,0.)
    def test_pid_integral(self):
        p=GapPID(); a=p.step(.2,0,.1,.45); b=p.step(.2,0,.1,.45); self.assertGreater(b,a)
    def test_pid_antiwindup(self):
        p=GapPID()
        for _ in range(100): p.step(10,0,.1,.45)
        self.assertEqual(p.integral,0.)
    def test_pid_reset(self):
        p=GapPID(); p.step(.2,0,.1,.45); p.reset(); self.assertIsNone(p.prev); self.assertEqual(p.integral,0.)
    def test_detour_target_behind(self):
        self.assertAlmostEqual(candidate_goals((0,0,0),(3,0,.25,0),1.1,False,'x')[0][0],1.9)
    def test_yield_side(self):
        goals=candidate_goals((0,0,0),(1.2,0,0,0),1.1,True,'x'); self.assertTrue(any(a[1]>1. for a in goals)); self.assertTrue(any(a[1]<-1. for a in goals))
    def test_path_reject_person(self):
        self.assertFalse(path_safe([(0,0),(4,0)],(0,0,0),(2,0,0,0),1.04))
    def test_path_accept_detour(self):
        self.assertTrue(path_safe([(0,0),(0,2),(4,2)],(0,0,0),(2,0,0,0),1.04))
    def test_path_reject_bad_start(self):
        self.assertFalse(path_safe([(4,4),(5,4)],(0,0,0),(2,0,0,0),1.04))
    def test_route_finish(self):
        self.assertEqual(route_command((0,0,0),[(0,0)],0)[3],'route_done')
    def test_route_forward_bound(self):
        self.assertLessEqual(route_command((0,0,0),[(0,0),(1,0)],0)[0],.22)
    def test_route_no_reverse(self):
        self.assertEqual(route_command((0,0,0),[(0,0),(-1,0)],0)[0],0.)

    def test_actual_pose_near_candidate(self):
        r=(-4.759017576,-.734442710,0); t=(-5.432613013,-1.960525574,0,0)
        g=candidate_goals(r,t,1.1,True,'y')
        self.assertLess(math.hypot(g[0][0]-r[0],g[0][1]-r[1]),.65)
        self.assertGreaterEqual(yield_clearance(g[0],t,'y'),1.19)
        self.assertEqual(len(g),12)
    def test_candidates_nearest_first(self):
        r=(0,0,0); t=(-.65,-1.2,0,0)
        g=candidate_goals(r,t,1.1,True,'y')
        ds=[math.hypot(x-r[0],y-r[1]) for x,y in g]
        self.assertEqual(ds,sorted(ds))
    def test_candidate_endpoint_not_inside_lane(self):
        for axis in ('x','y'):
            for q in candidate_goals((0,0,0),(.4,.8,0,0),1.1,True,axis):
                self.assertGreaterEqual(yield_clearance(q,(.4,.8,0,0),axis),1.19)
    def test_wait_for_person_approaching(self):
        self.assertFalse(walker_has_passed((0,0,0),(0,-1.5,0,.25),'y'))
    def test_resume_when_person_passed(self):
        self.assertTrue(walker_has_passed((0,0,0),(0,1.5,0,.25),'y'))
        self.assertTrue(walker_has_passed((0,0,0),(-1.5,0,-.25,0),'x'))
    def test_no_resume_for_stationary_or_near_person(self):
        self.assertFalse(walker_has_passed((0,0,0),(0,1.5,0,0),'y'))
        self.assertFalse(walker_has_passed((0,0,0),(0,.2,0,.25),'y'))
    def test_endpoint_precision(self):
        self.assertNotEqual(route_command((0,0,0),[(.17,0)],0)[3],'route_done')
        self.assertEqual(route_command((0,0,0),[(.1,0)],0)[3],'route_done')

class RecoveryTests(unittest.TestCase):
    def test_reported_close_gap_outward(self):
        r=(1.0448241233825684,0,0); t=(0,0,0,0)
        self.assertTrue(route_safe([(1.10,0),(1.4,.3)],r,t,1.1,True,True))
    def test_reported_gap_inward_rejected(self):
        self.assertFalse(route_safe([(1.02,0),(1.4,0)],(1.0448241233825684,0,0),(0,0,0,0),1.1,True))
    def test_close_tangent_allowed(self):
        self.assertTrue(retreat_segment_safe((1.0448,0),(1.0448,.3),(0,0),1.1,True))
    def test_close_no_yield(self):
        self.assertFalse(retreat_segment_safe((1.02,0),(1.2,0),(0,0),1.1,False))
    def test_hard_floor(self):
        self.assertFalse(retreat_segment_safe((.89,0),(1.2,0),(0,0),1.1,True))
    def test_close_no_inward_after_start(self):
        self.assertFalse(route_safe([(1.06,0),(1.04,0),(1.5,0)],(1.0448,0,0),(0,0,0,0),1.1,True))
    def test_forward_outward(self):
        self.assertTrue(forward_away((1.04,0,0),(0,0)))
        self.assertFalse(forward_away((1.04,0,math.pi),(0,0)))
    def test_resume_requires_arm(self):
        a=AutoResume(); self.assertFalse(a.ready(10,.1,True,True,1.2,1.1,False))
    def test_resume_after_motion(self):
        a=AutoResume(); a.arm()
        self.assertFalse(a.ready(10,.1,True,True,1.2,1.1,False))
        self.assertTrue(a.ready(10.6,.1,True,True,1.2,1.1,False))
        self.assertFalse(a.armed)
    def test_manual_clears_authorization(self):
        a=AutoResume(); a.arm(); a.clear()
        self.assertFalse(a.ready(11,.1,True,True,1.5,1.1,False))
    def test_resume_expired_range(self):
        a=AutoResume(); a.arm()
        self.assertFalse(a.ready(10,.1,True,True,5.01,1.1,False)); self.assertFalse(a.armed)
    def test_resume_guard_and_timer_reset(self):
        a=AutoResume(); a.arm()
        a.ready(10,.1,True,True,1.2,1.1,False)
        self.assertFalse(a.ready(11,.1,True,True,1.2,1.1,True))
        self.assertFalse(a.ready(11.1,.1,True,True,1.2,1.1,False))
        self.assertTrue(a.ready(11.7,.1,True,True,1.2,1.1,False))
    def test_resume_freshness_pause_and_close(self):
        a=AutoResume(); a.arm()
        for valid,moving,gap,dt in [(False,True,2,.1),(True,False,2,.1),(True,True,1.0448,.1),(True,True,2,0.)]:
            self.assertFalse(a.ready(10,dt,valid,moving,gap,1.1,False))
        self.assertIsNone(a.since)

class SmartStandbyTests(unittest.TestCase):
    def test_yielding_stationary_resume(self):
        a=AutoResume(); a.arm()
        self.assertFalse(a.ready(10,.1,True,False,1.1,1.1,False,yielding=True))
        self.assertTrue(a.ready(10.6,.1,True,False,1.1,1.1,False,yielding=True))
        self.assertFalse(a.armed)
    def test_yield_requires_auto_authorization(self):
        a=AutoResume(); a.arm(); a.clear()
        self.assertFalse(a.ready(10,.1,True,False,1.1,1.1,False,yielding=True))
    def test_yield_close_recovery_floor(self):
        a=AutoResume(); a.arm()
        self.assertFalse(a.ready(10,.1,True,False,.89,1.1,False,yielding=True))
        self.assertFalse(a.ready(10.6,.1,True,False,.89,1.1,False,yielding=True))
        self.assertFalse(a.ready(11,.1,True,False,1.0,1.1,False,yielding=True))
        self.assertTrue(a.ready(11.6,.1,True,False,1.0,1.1,False,yielding=True))
    def test_yield_blocked_stale_and_paused(self):
        a=AutoResume(); a.arm()
        for valid,dt,blocked in [(False,.1,False),(True,.1,True),(True,0.,False)]:
            self.assertFalse(a.ready(10,dt,valid,False,1.2,1.1,blocked,yielding=True))
            self.assertFalse(a.ready(11,dt,valid,False,1.2,1.1,blocked,yielding=True))
    def test_debounce_intent_change(self):
        a=AutoResume(); a.arm()
        self.assertFalse(a.ready(10,.1,True,True,1.2,1.1,False))
        self.assertFalse(a.ready(10.6,.1,True,False,1.2,1.1,False,yielding=True))
        self.assertTrue(a.ready(11.2,.1,True,False,1.2,1.1,False,yielding=True))
    def test_task_pause_does_not_resume(self):
        a=AutoResume(); a.arm()
        for sim in (10.,11.,12.): self.assertFalse(a.ready(sim,.1,True,False,1.2,1.1,False))
    def test_yield_out_of_range_clears(self):
        a=AutoResume(); a.arm()
        self.assertFalse(a.ready(10,.1,True,False,5.1,1.1,False,yielding=True))
        self.assertFalse(a.armed)
    def test_controller_yield_front_vs_near_and_manual(self):
        import sys, types
        from unittest.mock import patch
        from types import SimpleNamespace as NS
        calls=[]
        n=NS(robot=((0,0,0),),target=((1.1,0,0,0),),scans={'2d':((True,False),),'3d':((False,False),)},active={'navigate':False},gap_set=1.1,reason='',fresh=lambda *a:True,get_parameter=lambda k:NS(value=True),on_mode=lambda m:calls.append(m.data),report=lambda **kw:None)
        c=FollowController.__new__(FollowController); c.n=n; c.resume=AutoResume(); c.patrol_state=lambda *a:'yielding'
        modules={'std_msgs':types.ModuleType('std_msgs'),'std_msgs.msg':types.ModuleType('std_msgs.msg')}
        modules['std_msgs.msg'].String=lambda **kw:NS(**kw)
        with patch.dict(sys.modules,modules):
            c.standby_tick(10,10,.1); self.assertEqual(calls,[])
            c.resume.arm(); n.scans['2d']=((True,True),)
            c.standby_tick(10,10,.1); c.standby_tick(11,11,.1); self.assertEqual(calls,[])
            n.scans['2d']=((True,False),)
            c.standby_tick(12,12,.1); c.standby_tick(12.6,12.6,.1)
            self.assertEqual(calls,['follow_me']); self.assertEqual(n.reason,'auto_resume_yield_recovery')

if __name__=='__main__': unittest.main(verbosity=2)
