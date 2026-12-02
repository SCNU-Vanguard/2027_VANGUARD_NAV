from pathlib import Path
import pytest
import yaml
from sentry_decision.config import load_strategy
from sentry_decision.core import DecisionEngine, Match
from sentry_decision.tree import BehaviourTree, Status
from sentry_decision.geometry import inside, path_inside

CONFIG=Path(__file__).resolve().parents[1]/'config/strategy_rmuc_2027_patrol.yaml'

@pytest.fixture
def engine():
    return DecisionEngine(load_strategy(CONFIG))


def step(e,now,hp=400,ammo=300,pose=None,play=4,trusted=True):
    e.update_match(Match(play,0,hp,ammo,1500),now)
    e.update_pose(*(pose or e.pose or (3.,2.)),now)
    e.update_localization(trusted,now)
    return e.step(now)


def arrive(e,now,hp=400,ammo=300):
    o=step(e,now,hp,ammo)
    e.update_pose(*e.cfg['points'][o.target][:2],now)
    assert e.reached(o.phase,o.target)
    assert not e.reached(o.phase,o.target)
    return o


def finish_outbound(e):
    for n,name in enumerate(e.cfg['outbound']):
        assert arrive(e,n).target == name


def test_guards_and_match_reset(engine):
    assert engine.step(0).phase=='SAFE_HOLD'
    assert step(engine,1).target=='west_lower'
    assert engine.step(3).reason=='match_missing_or_stale'
    assert step(engine,4,trusted=False).phase=='SAFE_HOLD'
    assert step(engine,5,play=0).phase=='WAIT'
    assert step(engine,6).target=='west_lower'
    engine.pose_time=None
    assert engine.step(6).reason=='map_pose_missing_or_stale'


def test_route_requires_nav2_success_and_patrol_cycles(engine):
    o=step(engine,0,pose=engine.cfg['points']['west_lower'][:2])
    assert o.target=='west_lower' and engine.outbound_index==0
    finish_outbound(engine)
    o=arrive(engine,10)
    assert o.phase=='PATROL' and o.target=='patrol_a'
    assert not step(engine,10.5).navigation_enabled
    assert step(engine,11.1).target=='patrol_b'
    assert engine.tree.status==Status.RUNNING


def test_far_or_stale_arrival_cannot_advance(engine):
    step(engine,0)
    assert not engine.reached('OUTBOUND','west_lower')
    assert not engine.reached('PATROL','west_lower')
    assert engine.outbound_index==0


def test_supply_in_tunnel_returns_to_entry_then_reverse_breadcrumbs(engine):
    for n in range(5): arrive(engine,n)
    assert step(engine,5,pose=(13.1,13.5)).target=='tunnel_exit'
    o=step(engine,6,hp=100)
    assert o.phase=='RETURN_SUPPLY' and o.target=='tunnel_entry'
    assert engine.return_route==['tunnel_entry','tunnel_approach','outpost_front','west_upper','west_lower','supply']
    # HP recovers en route: must still physically return through all waypoints.
    assert step(engine,7,hp=400).target=='tunnel_entry'
    for n in range(len(engine.return_route)):
        arrive(engine,8+n,hp=200,ammo=100)
    assert step(engine,20,hp=200,ammo=100).phase=='RESUPPLY'
    assert step(engine,21,hp=380,ammo=279).phase=='RESUPPLY'
    assert step(engine,22,hp=380,ammo=280).target=='west_lower'


def test_supply_from_patrol_retraces_anchor_and_tunnel(engine):
    finish_outbound(engine)
    step(engine,10,pose=engine.cfg['points']['patrol_b'][:2])
    o=step(engine,11,ammo=29)
    assert o.phase=='RETURN_SUPPLY'
    assert 'tunnel_exit' in engine.return_route and 'tunnel_entry' in engine.return_route
    assert engine.return_route[-1]=='supply'


def test_supply_has_priority_over_enemy(engine):
    step(engine,0)
    engine.update_enemy(True,True,1.,.1)
    assert step(engine,.1,hp=100).phase=='RESUPPLY'
    assert not engine.output.fire


def test_enemy_halts_navigation_and_resumes_exact_waypoint(engine):
    step(engine,0)
    engine.update_enemy(True,True,1.,.1)
    o=step(engine,.1)
    assert o.phase=='ENGAGE' and not o.navigation_enabled and not o.fire
    assert 'halt:outbound' in engine.trace
    engine.nav_idle=True
    for n in range(1,6):
        now=.1+n*.1
        engine.update_enemy(True,True,1.,now)
        engine.update_motion(0.,0.,now)
        o=step(engine,now)
    assert o.fire
    engine.update_motion(.1,0.,.65)
    assert not step(engine,.65).fire
    assert not step(engine,1.).fire  # stale observation stops pellets immediately
    assert step(engine,1.).phase=='ENGAGE'
    assert step(engine,1.7).target=='west_lower'


def test_fire_needs_alignment_idle_fresh_motion_and_continuous_stop(engine):
    step(engine,0)
    for n in range(6):
        now=n*.1
        engine.update_enemy(True,False,1.,now)
        engine.update_motion(0,0,now)
        assert not step(engine,now).fire
    engine.update_enemy(True,True,1.,.6)
    assert not step(engine,.6).fire # Nav2 not idle
    engine.nav_idle=True
    assert step(engine,.6).fire
    engine.update_enemy(True,True,1.,1.)
    assert not step(engine,1.).fire # odometry stale
    engine.update_motion(0,0,1.)
    assert not step(engine,1.).fire # restart settle timer after missing motion
    engine.update_enemy(False,True,1.,1.1)
    assert not step(engine,1.1).fire


def test_enemy_during_patrol_preserves_index_and_fence_stops_escape(engine):
    finish_outbound(engine)
    step(engine,10)
    engine.update_enemy(True,False,.9,10.1)
    assert step(engine,10.1).phase=='ENGAGE'
    assert step(engine,11.2).target=='patrol_a'
    o=step(engine,11.3,pose=(16.,11.))
    assert o.reason=='outside_patrol_boundary' and not o.navigation_enabled


def test_convex_fence_contains_segments_and_rejects_detours(engine):
    p=engine.cfg['patrol']['polygon'];m=engine.cfg['patrol']['boundary_margin']
    a=engine.cfg['points']['patrol_a'][:2];b=engine.cfg['points']['patrol_b'][:2]
    assert path_inside([a,b],p,m)
    assert not path_inside([a,(16.,13.),b],p,m)
    assert not path_inside([],p,m)
    assert not inside((float('nan'),12),p)


@pytest.mark.parametrize('change',[
    lambda c:c.update(schema='old'),
    lambda c:c['thresholds'].update(exit_hp=100),
    lambda c:c['thresholds'].update(arrival_radius=0),
    lambda c:c['thresholds'].update(enemy_timeout=-1),
    lambda c:c['points'].update(patrol_a=[0,0,0]),
    lambda c:c['patrol'].update(polygon=[[0,0],[0,1],[1,0]]),
    lambda c:c['tree']['selector'].reverse(),
])
def test_invalid_configuration_rejected(tmp_path,change):
    c=load_strategy(CONFIG);change(c)
    p=tmp_path/'bad.yaml';p.write_text(yaml.safe_dump(c))
    with pytest.raises(ValueError): load_strategy(p)


def test_bt_running_preemption_and_success_failure():
    condition={'high':False};halts=[];trace=[]
    tree=BehaviourTree({'selector':[{'sequence':[{'condition':'high'},{'action':'high'}]},{'action':'low'}]})
    acts={'high':lambda:Status.RUNNING,'low':lambda:Status.RUNNING}
    assert tree.tick({'high':lambda:condition['high']},acts,trace,halts.append)==Status.RUNNING
    condition['high']=True
    tree.tick({'high':lambda:condition['high']},acts,trace,halts.append)
    assert halts==['low']
    tree.halt(halts.append)
    assert halts==['low','high']
    t=BehaviourTree({'sequence':[{'action':'ok'},{'action':'fail'}]})
    assert t.tick({}, {'ok':lambda:Status.SUCCESS,'fail':lambda:Status.FAILURE},[],halts.append)==Status.FAILURE


def test_recovery_away_from_supply_does_not_release_return(engine):
    for n in range(3): arrive(engine,n)
    assert step(engine,4,hp=100,pose=(12.,13.)).phase=='RETURN_SUPPLY'
    assert step(engine,5,hp=400).phase=='RETURN_SUPPLY'
    assert engine.supplying


def test_early_supply_keeps_unvisited_tunnel_out_of_return(engine):
    arrive(engine,0)
    assert step(engine,1,hp=100,pose=(7.,8.)).target=='west_lower'
    assert engine.return_route==['west_lower','supply']


def test_outpost_hp_no_longer_changes_mission(engine):
    step(engine,0)
    engine.update_match(Match(4,2,400,300,0),.1)
    assert engine.step(.1).target=='west_lower'
