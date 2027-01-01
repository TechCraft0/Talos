import unittest

from dynamic_lap_analysis import analyze, summarize


def good_trace():
    rows=[]
    for k in range(320):
        t=k*.05
        phase=round(t,2)
        stopped=3.5<=phase<5 or 7.0<=phase<8.2 or 10.0<=phase<11.4 or 13.0<=phase<14.8
        speed=0. if stopped else 1.6
        actors=[]
        if phase<6:
            actors.append(dict(role="lead_car",id=1,x=10.,y=0.,speed=0. if 3<=phase<5 else 1.5,
                               clearance_m=5.5,center_distance_m=10.))
        if 6.2<=phase<=8.3:
            actors.append(dict(role="crossing_pedestrian",id=2,x=7.,
                               y=1. if 6.7<=phase<8.2 else 2.8,speed=1.2,clearance_m=4.2))
        if 9.2<=phase<=11.5:
            actors.append(dict(role="cyclist",id=3,x=8.,
                               y=1. if 9.6<=phase<11.4 else -2.9,speed=1.5,clearance_m=4.8))
        if 12.2<=phase<=15.5:
            actors.append(dict(role="clearance_vehicle",id=4,x=8.0,y=.7,
                               speed=0. if phase<14.8 else 2.1,clearance_m=3.1))
        rows.append(dict(simulation_time=t,speed=speed,brake=.9 if stopped else 0.,
                         throttle=0. if stopped else .2,actors=actors,sensor_ipc_ms=.04))
    return dict(summary=dict(lap=dict(complete=True,visited=195,checkpoints=195,collisions=0,
                                      interventions=0,length_m=372.5,reached_m=372.5),
                            scenario_events={"lead_stop":60,"lead_resume":100,"pedestrian_crossing":130,
                                             "pedestrian_clear":164,"cyclist_moving":185,"cyclist_merge_command":187,
                                             "cyclist_enter":192,"cyclist_clear":228,
                                             "clearance_vehicle_active":244,"clearance_vehicle_depart":296}),
                trace=rows)


class DynamicAnalysisTest(unittest.TestCase):
    def test_complete_dynamic_evidence(self):
        result=analyze(good_trace())
        for name in ("follow","pedestrian_yield","cyclist_yield","obstacle_avoidance"):
            self.assertEqual(result[name]["status"],"passed",result[name])
        self.assertEqual(result["obstacle_avoidance"]["avoidance"],"brake_to_stop")
        self.assertTrue(result["stop_resume"])
        self.assertTrue(result["dynamic_acceptance"])
        self.assertEqual(result["clearance"]["obstacle"]["event_footprints"]["m"],3.1)
        self.assertEqual(result["timings_ms"]["sensor_ipc_ms"]["p95"],.04)

    def test_clean_lap_is_not_a_dynamic_lap(self):
        fixture=good_trace()
        for row in fixture["trace"]:
            row["actors"]=[]
        score=analyze(fixture)
        self.assertEqual(score["lap"]["status"],"passed")
        self.assertEqual(score["follow"]["status"],"unmeasured")
        self.assertFalse(score["dynamic_acceptance"])

    def test_collision_invalidates_nearly_perfect_telemetry(self):
        fixture=good_trace()
        fixture["summary"]["lap"]["collisions"]=1
        self.assertFalse(analyze(fixture)["dynamic_acceptance"])

    def test_center_distance_never_a_footprint_clearance(self):
        fixture=good_trace()
        for row in fixture["trace"]:
            for obj in row["actors"]:
                obj["center_distance_m"]=10.
                obj.pop("clearance_m")
        result=analyze(fixture)
        clearance=result["clearance"]["pedestrian"]
        self.assertEqual(clearance["all_centers"]["m"],10.)
        self.assertIsNone(clearance["event_footprints"]["m"])

    def test_sampling_gap_does_not_count_as_sustained_following(self):
        fixture=good_trace()
        fixture["trace"]=[row for i,row in enumerate(fixture["trace"]) if i%10==0]
        self.assertEqual(analyze(fixture)["follow"]["status"],"not_passed")

    def test_timing_missing_values(self):
        self.assertEqual(summarize([None,.1,float("inf"),.2])["count"],2)
        self.assertEqual(summarize([]),{"count":0})

    def test_moving_encounter_alone_cannot_replace_merge(self):
        fixture=good_trace()
        del fixture["summary"]["scenario_events"]["cyclist_enter"]
        for row in fixture["trace"]:
            if 9.2<=row["simulation_time"]<=11.5:
                row.update(speed=1.6,brake=0.,throttle=.3)
        score=analyze(fixture)
        self.assertEqual(score["cyclist_encounter"]["status"],"passed")
        self.assertFalse(score["dynamic_acceptance"])

    def test_braking_before_merge_cannot_count(self):
        fixture=good_trace()
        fixture["summary"]["scenario_events"].update(cyclist_merge_command=215,cyclist_enter=216)
        for row in fixture["trace"][215:228]:
            row.update(speed=1.6,brake=0.,throttle=.3)
        self.assertEqual(analyze(fixture)["cyclist_yield"]["status"],"not_passed")

    def test_obstacle_stop_without_resume_fails_despite_lead_restart(self):
        fixture=good_trace()
        for row in fixture["trace"][297:]:
            row.update(speed=0.,brake=1.,throttle=0.)
        result=analyze(fixture)
        self.assertTrue(result["lead_stop"]["stop_then_resume"])
        self.assertFalse(result["obstacle_avoidance"]["stop_then_resume"])
        self.assertFalse(result["dynamic_acceptance"])

    def test_lateral_pass_with_clearance_needs_no_obstacle_stop(self):
        fixture=good_trace()
        for row in fixture["trace"][244:310]:
            row.update(speed=1.6,brake=0.,throttle=.2)
            actor=row["actors"][0]
            actor.update(x=5.-5.*(row["simulation_time"]-12.2),
                         y=.7 if row["simulation_time"]<12.5 else 3.)
        result=analyze(fixture)
        self.assertEqual(result["obstacle_avoidance"]["avoidance"],"lateral_pass")
        self.assertTrue(result["dynamic_acceptance"])
