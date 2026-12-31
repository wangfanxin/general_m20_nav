"""Desktop integration including real native planning when pct-setup was run."""
import hashlib
from pathlib import Path
import sys

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[2]
PLAN = ROOT/"src/planner/plan_manage"
sys.path[:0] = [str(ROOT), str(PLAN/"scripts"), str(PLAN/"test")]
import map_route_editor as editor  # noqa: E402
from sim_m20_passage import scene  # noqa: E402
from tools.pct_preprocess import pct_global  # noqa: E402

native = pytest.mark.skipif(not pct_global.NATIVE.is_file(), reason="requires pct-setup")


def desktop(tmp_path, kind, width):
    xyz, _, a, b, _ = scene(kind, width, .017)
    file = tmp_path/"passage.pcd"
    header = f"FIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nPOINTS {len(xyz)}\nDATA binary\n"
    file.write_bytes(header.encode()+xyz.tobytes())
    cache = editor.PlanningCache(xyz, envelope=editor.DESKTOP)
    cache.desktop = pct_global.DesktopPlanner(cache, file, hashlib.sha256(file.read_bytes()).hexdigest())
    return cache, [a, (*b, -.50)]


@native
def test_native_turn_and_repeatable_taps(tmp_path):
    cache, taps = desktop(tmp_path, "corner", 1.6)
    for order in [taps, taps[::-1]]:
        r = editor.plan_pct(cache, order)
        stats = r["validation"]["stats"]
        assert stats["optimizer"]["upstream_legs"] == 1
        assert stats["optimizer"]["fitted"] > 0
        assert not stats["near_guard"] and not stats["gait_sections"]
        assert not editor.execution_route_error(cache, r["waypoints"])
        assert not cache.pct().supported(r["waypoints"])
        assert np.allclose([r["waypoints"][0], r["waypoints"][-1]], order)
    cache, taps = desktop(tmp_path, "straight", 2.)
    taps.insert(1, (1.44, .12, -.50))
    r = editor.plan_pct(cache, taps, stop_targets=[1])
    assert r["checkpoints"] == r["via"]
    np.testing.assert_allclose(r["waypoints"][r["via"][0]], taps[1])
    moving = editor.plan_pct(cache, taps)
    assert not moving["checkpoints"]
    assert len(moving["via"]) == 1
    assert abs(moving["waypoints"][moving["via"][0]][1]-.017) < .1


@native
def test_guarded_edges_and_blocked_passage(tmp_path):
    narrow, taps = desktop(tmp_path, "straight", .60)
    stats = editor.plan_pct(narrow,taps)["validation"]["stats"]
    assert stats["near_guard"] and stats["optimizer"]["guarded"]
    assert not stats["optimizer"]["fitted"]
    blocked, taps = desktop(tmp_path, "straight", .44)
    with pytest.raises(ValueError):
        editor.plan_pct(blocked,taps)


def test_unavailable_solver_preserves_validated_route(tmp_path, monkeypatch):
    cache, taps = desktop(tmp_path, "straight", 2.)
    monkeypatch.setattr(pct_global, "NATIVE", tmp_path/"absent")
    monkeypatch.setattr(pct_global, "_build_attempted", True)
    r = editor.plan_pct(cache,taps)
    assert r["validation"]["stats"]["optimizer"]["unavailable"]
    cache.desktop = None
    assert r["waypoints"] == editor.plan_pct(cache,taps)["waypoints"]


def test_dual_returns_keep_support_and_real_steps():
    x,y = np.mgrid[-1:5:.06, -1:1:.06].reshape(2,-1)
    # Repeated floor returns plus a second scattered band. There are no
    # lower returns under the separate, solid 15 cm step.
    floor = np.c_[x, y, .15*(x>3.2)]
    echo = floor[(x>1.) & (x<2.2)] + [0.,0.,.11]
    cloud = np.vstack((floor,echo,floor+[0.,0.,3.])).astype("f")
    t = editor.PlanningCache(cloud, envelope=editor.DESKTOP).pct()
    x,y,z = t.xyz.T
    core = (x>1.35)&(x<1.85)&(abs(y)<.5)&(abs(z-.11)<.001)
    assert core.sum()>=20
    assert np.allclose(t.cells[core,5], 0.)
    assert np.allclose(t.xyz[core,2], .11)
    assert np.allclose(t.cells[(x>3.6)&(z<1.),5], .15)
    assert np.allclose(t.cells[(x>1.35)&(x<1.85)&(z>2.),5], 3.)
    zones = editor.gait_zones([[0.,0.,0.],[3.,0.,0.],[4.,0.,.15]], .5, t)
    assert len(zones)==1 and zones[0]["kind"]=="steps" and zones[0]["start_m"]>3.


@pytest.mark.parametrize("terrain", ["steps", "grade"])
def test_path_conditioned_planes_preserve_the_ascent(terrain):
    x,y = np.mgrid[-5:9:.06,-1.5:1.5:.06].reshape(2,-1)
    if terrain=="steps":
        z = .15*np.floor(np.clip((x+.12)/.36,0,6))
    else:
        z = np.clip((x+.12)/4,0,.9)
    xyz = np.c_[x,y,z+np.random.default_rng(19).normal(0.,.008,len(x))].astype("f")
    cache = editor.PlanningCache(xyz,envelope=editor.DESKTOP)
    cells = cache.pct().cells.copy()
    taps = [[-4.2,0.,0.],[7.8,0.,.9]]
    for order in [taps,taps[::-1]]:
        result = editor.plan_pct(cache,order)
        stats = result["validation"]["stats"]
        fit = stats["flat_search"]
        assert 2 <= fit["passes"] <= 3 and fit["projected"]
        assert len(fit["planes"])==2
        assert [zone["kind"] for zone in stats["terrain"]]==[terrain]
        assert all(abs(p["body_z"]-p["ground_z"]-.5)<.0001 for p in fit["planes"])
        q = np.array(result["waypoints"])
        assert np.ptp(q[q[:,0]<-1.8,2])<.001 and np.ptp(q[q[:,0]>5,2])<.001
        assert abs(abs(q[-1,2]-q[0,2])-.9)<.02
        assert sum((q[:,2]>.12)&(q[:,2]<.78))>=2
        np.testing.assert_array_equal(cells,cache.pct().cells)


def test_same_pillar_sampled_twice_is_not_two_steps():
    # A 10 cm sampling interval visits some 12 cm columns twice. Moving
    # the first station must not promote one isolated high row to a bump.
    x,y = np.mgrid[-2.:4.:.06,-1.:1.:.06].reshape(2,-1)
    xyz = np.c_[x,y,.11*(np.abs(x-1.2)<.045)].astype("f")
    t = editor.PlanningCache(xyz,envelope=editor.DESKTOP).pct()
    for offset in np.arange(0.,.12,.01):
        path = [[-1.+offset,0.,0.],[3.+offset,0.,0.]]
        assert not editor.gait_zones(path,.5,t)


def test_map_wide_level_reused_across_routes_and_not_across_decks():
    # Entire floor gently bows by a little more than one 12 cm cell.
    # Extremes in a small area must not veto every other cell.
    x,y = np.mgrid[-9.:9.01:.06,-1.2:1.21:.06].reshape(2,-1)
    z = .061*np.sin(x*.24)
    ground = np.c_[x,y,z]
    cloud = np.vstack((ground,ground+[0.,0.,3.])).astype('f')
    cache = editor.PlanningCache(cloud,envelope=editor.DESKTOP)
    t = cache.pct()
    assert np.ptp(t.xyz[t.xyz[:,2]<1.,2])>.12
    levels = []
    for deck in (0.,3.):
        ids = []
        for a,b in ((-5.,5.),(4.,-2.)):
            taps = [[a,0.,deck],[b,0.,deck]]
            result = editor.plan_pct(cache,taps)
            fit = result["validation"]["stats"]["flat_search"]
            assert fit["status"]=="accepted" and len(fit["planes"])==1
            key = fit["planes"][0]["patch"]
            ids.append(key)
            assert key>0 and (t.patch==key).sum()>500
            assert np.ptp(t.floor_z[t.patch==key])==0
            assert np.allclose(np.asarray(result["waypoints"])[:,2],
                               t.floor_z[t.patch==key][0],atol=1.e-5)
        assert len(set(ids))==1
        levels.append(ids[0])
    assert levels[0]!=levels[1]


def test_level_envelope_cannot_hide_guard_return_or_step():
    x,y = np.mgrid[-2.:2.:.06,-1.:1.:.06].reshape(2,-1)
    floor = np.c_[x,y,np.zeros_like(x)]
    cache = editor.PlanningCache(np.vstack((floor,[0.,.30,.31])).astype('f'),
                                 envelope=editor.DESKTOP)
    stats = {}
    # Raising the reference by 5 cm must not move a 31 cm return below
    # the 29 cm exclusion band. The point is outside the hard body radius.
    assert not editor.execution_route_error(cache,[[-1.,0.,.05],[1.,0.,.05]],stats)
    assert stats["near_guard"]
    # A solid measured step remains above its surrounding floor even
    # when both patches are traversable and connected.
    floor[:,2] = np.where(x>.4,.15,0.)
    t = editor.PlanningCache(floor.astype('f'),envelope=editor.DESKTOP).pct()
    a,b = [t._endpoint([v,0.,h],1) for v,h in [(-1.,0.),(1.5,.15)]]
    assert t.cells[a,4]==t.cells[b,4]
    assert t.patch[a] and t.patch[b] and t.patch[a]!=t.patch[b]
    assert t.floor_z[b]-t.floor_z[a]==pytest.approx(.15)


def test_level_curve_keeps_pins_and_never_bridges_missing_support(tmp_path):
    cache,_ = desktop(tmp_path,"straight",2.)
    planner = cache.desktop
    x = np.arange(.24,3.24,.24)
    path = np.c_[x,.12*np.cos(np.pi*np.arange(len(x))),np.full_like(x,-.5)]
    path[[0,-1],1] = 0.
    trial = planner._level_candidate(path,editor.execution_route_error,[160])
    assert trial is not None and np.allclose(trial[:,1],0.)
    assert np.array_equal(trial[[0,-1]],path[[0,-1]])
    xyz = cache.points[np.abs(cache.points[:,0]-2.0)>.48]
    planner.cache = editor.PlanningCache(xyz,envelope=editor.DESKTOP)
    assert planner._level_candidate(path,editor.execution_route_error,[160]) is None


def test_corridor_cost_keeps_guard_and_topology():
    t = editor.PlanningCache(scene("straight",1.6,.017)[0],envelope=editor.DESKTOP).pct()
    before = t.single_field()
    field = t.single_field(balance=True)
    np.testing.assert_array_equal(np.delete(before,3,axis=1),np.delete(field,3,axis=1))
    soft = (before[:,3]>0)&(before[:,3]<20)
    guard = before[:,3]>=32
    assert soft.any() and guard.any()
    np.testing.assert_allclose(field[soft,3],before[soft,3]/8)
    np.testing.assert_allclose(field[guard,3],before[guard,3],atol=1e-5)
    np.testing.assert_array_equal(before,t.single_field())


def test_clearance_preference_keeps_support_and_saturates():
    t = editor.PlanningCache(scene("straight",2.,.017)[0],envelope=editor.DESKTOP).pct()
    fields = [t.single_field(balance=True,preference=mode)
              for mode in ("balanced","compact","wide")]
    base, compact, wide = fields
    for field in fields[1:]:
        np.testing.assert_array_equal(np.delete(field,3,axis=1),np.delete(base,3,axis=1))
    distance = t.cells[:,13]
    outside = distance>editor.GUARD_HALF_WIDTH+2*editor.RES
    assert outside.any() and np.any(wide[:,3]>base[:,3])
    assert np.any(compact[:,3]<base[:,3])
    np.testing.assert_array_equal(wide[outside,3],base[outside,3])
    with pytest.raises(ValueError):
        t.single_field(balance=True,preference="unknown")


@pytest.mark.parametrize('angle',[0.,31.,83.,167.])
def test_shifted_passage_and_solid_barrier(angle):
    # No privileged hallway axis or altitude. Same configuration for a
    # traversable door and for a closed wall on either side of the origin.
    a = np.deg2rad(angle)
    rot = np.array([[np.cos(a),np.sin(a),0.],[-np.sin(a),np.cos(a),0.],[0.,0.,1.]])
    def move(p):
        return (np.asarray(p) @ rot + [-4.2,2.3,1.6]).astype("f")
    for width in (1.4,0.):
        xyz,_,start,end,_ = scene("diagonal",width,.017)
        cache = editor.PlanningCache(move(xyz),envelope=editor.DESKTOP)
        t = cache.pct()
        taps = move([start,(*end,-.5)]).tolist()
        field = t.single_field(balance=True,preference="wide")
        if not width:
            with pytest.raises(ValueError):
                t.profiles(taps,field=field)
            continue
        _,path = t.profiles(taps,field=field)
        stats = {}
        assert not editor.execution_route_error(cache,path,stats)
        assert not stats["near_guard"]


def test_relaxation_keeps_pins_and_refuses_a_shortcut_through_a_wall(tmp_path):
    cache,_ = desktop(tmp_path,"straight",2.)
    planner = cache.desktop
    planner.wide = True
    x = np.arange(.24,3.24,.24)
    p = np.c_[x,.08*np.cos(np.pi*np.arange(len(x))),np.full_like(x,-.5)]
    p[[0,-1],1] = 0.
    q = planner._relax(p,editor.execution_route_error)
    np.testing.assert_array_equal(q[[0,-1]],p[[0,-1]])
    assert pct_global._variation(q)<pct_global._variation(p)
    # A central chord would pass within the guard of the obstacle.
    planner.cache = editor.PlanningCache(np.vstack((cache.points,[1.5,.30,-.05])),
                                         envelope=editor.DESKTOP)
    assert not planner._acceptable(q,p,editor.execution_route_error)


def test_chord_across_long_drifting_floor_and_obstacle(tmp_path):
    # More than 30 m long and over 22 cm of gradual Z change.
    x,y = np.mgrid[-1.:42.:.10,-1.5:1.51:.10].reshape(2,-1)
    xyz = np.c_[x,y,-.008*x].astype("f")
    s = np.linspace(0.,40.,101)
    path = np.c_[s,.30*np.sin(s*np.pi/5.),-.008*s]
    planner = pct_global.DesktopPlanner(editor.PlanningCache(xyz),tmp_path/"unused","")
    check = editor.execution_route_error
    trial = planner._straighten(path,check,[300])
    np.testing.assert_allclose(trial[:,1],0.,atol=1e-6)
    np.testing.assert_array_equal(trial[:,2],path[:,2])
    np.testing.assert_array_equal(trial[[0,-1]],path[[0,-1]])
    # Off-centre hit enters only the 33 cm guard on the chord.
    obstacle = [2.5,-.30,.4]
    planner.cache = editor.PlanningCache(np.vstack((xyz,obstacle)).astype("f"))
    stats = {}
    assert not check(planner.cache,trial,stats) and stats["near_guard"]
    detour = planner._straighten(path,check,[300])
    assert not check(planner.cache,detour,stats) and not stats["near_guard"]
    assert not planner.cache.pct().supported(detour)
    assert pct_global._variation(detour)<pct_global._variation(path)


def _island_cloud(side, rise, *, stairs=False):
    i,j = np.mgrid[-24:25,-16:17].reshape(2,-1)
    layer = np.clip(1+i//3,0,4) if stairs else ((i>=0)&(i<side)&(j>=0)&(j<side))
    return np.c_[i*.12,j*.12,rise*layer].astype("f")


@pytest.mark.parametrize("side,rise,stairs,waive",[
    (2,.10,False,True),(4,.12,False,True),(2,.14,False,False),
    (6,.10,False,False),(2,.10,True,False),(2,-.10,False,False)])
def test_small_rise_exemption_is_local_and_does_not_change_topology(side,rise,stairs,waive):
    t = editor.PlanningCache(_island_cloud(side,rise,stairs=stairs),envelope=editor.DESKTOP).pct()
    before = t.cells.copy()
    f = t.single_field()
    np.testing.assert_array_equal(t.cells,before)
    np.testing.assert_array_equal(f[:,[0,1,2,4]],before[:,[0,1,2,4]])
    assert np.all(f[:,3]>=t.cells[:,6])
    edge = (t.cells[:,0]==-1)&(t.cells[:,1]==0)
    assert t.cells[edge,3].item()>10
    if waive:
        assert np.count_nonzero(f[:,12])==side*side
        assert np.allclose(f[:,10],0.)
        # Boundary cells still pay the original sparse-support penalty.
        assert np.allclose(f[:,3],t.cells[:,6])
        assert np.allclose(f[(f[:,12]>0)|edge,3],0.)
        assert np.isclose(t.xyz[:,2].max(),rise)
    else:
        assert not np.any(f[:,12])
        assert f[edge,3].item()>10


def test_low_feature_requires_closed_ring_and_keeps_obstacle_inflation():
    cloud = _island_cloud(2,.10)
    broken = cloud[~((cloud[:,0]==-.12)&(cloud[:,1]==0))]
    t = editor.PlanningCache(broken,envelope=editor.DESKTOP).pct()
    assert not np.any(t.cells[:,12])
    cloud = np.vstack((cloud,[.12,.60,.50])).astype("f")
    t = editor.PlanningCache(cloud,envelope=editor.DESKTOP).pct()
    idx = t.cells[:,12]>0
    assert idx.sum()==4
    assert np.all(t.cells[idx,11]>=t.cells[idx,6]) and np.any(t.cells[idx,11]>0)


def test_one_search_no_route_feedback_and_preserves_waypoint(monkeypatch,tmp_path):
    cache,taps = desktop(tmp_path,"straight",2.)
    t = cache.pct()
    def no_feedback(*args,**kwargs):
        raise AssertionError("desktop planning must not iterate route fits")
    monkeypatch.setattr(t,"route_planes",no_feedback)
    monkeypatch.setattr(t,"replan",no_feedback)
    taps.insert(1,(1.44,.12,-.50))
    for baseline in (True,False):
        plan = editor.plan_pct(cache,taps,baseline=baseline,stop_targets=[1])
        diag = plan["validation"]["stats"]["flat_search"]
        assert diag["passes"]==1 and diag["status"]==("baseline" if baseline else "static")
        assert diag["grid_xy_m"]>0 and diag["grid_turns"]>=0
        assert any(np.allclose(p,taps[1]) for p in plan["waypoints"])


@pytest.mark.parametrize("terrain", ["echo", "tread", "ramp", "void", "ledge"])
def test_reference_requires_original_floor_evidence_in_every_strip(terrain):
    x,y = np.mgrid[-4.:4.:.06, -1.2:1.2:.06].reshape(2,-1)
    strip = (x > -.72) & (x < .72)
    z = np.zeros_like(x)
    if terrain == "ramp":
        z = np.clip((x+.72)*.05, 0., .072)
    if terrain == "tread":
        z[strip] = .09
    if terrain == "ledge":
        z[x > 1.92] = .05
    xyz = np.c_[x,y,z]
    if terrain == "echo":
        xyz = np.vstack((xyz, xyz[strip]+[0.,0.,.09]))
    if terrain == "void":
        xyz = xyz[~strip]
    # A second floor with the same XY must not count as evidence.
    cache = editor.PlanningCache(np.vstack((xyz, np.c_[x,y,x*0.+3.])).astype("f"),
                                 envelope=editor.DESKTOP)
    path = [[float(u),0.,.09 if abs(u)<.72 else 0.] for u in np.linspace(-3.,3.,31)]
    before = cache.pct().raw
    result = cache.pct().level_reference(path,cache.nearby)
    assert cache.pct().raw == before
    if terrain == "echo":
        assert result == [[u,v,0.] for u,v,_ in path]
        assert not editor.execution_route_error(cache,result)
        assert not cache.pct().supported(result)
    else:
        assert result is None


def test_reference_identity_checks_map_envelope_and_exact_xyz():
    from types import SimpleNamespace
    from m20_pct import UNCALIBRATED
    cache = editor.PlanningCache(np.zeros((2, 3)), envelope=UNCALIBRATED)
    cache.desktop = SimpleNamespace(digest='a'*64)
    pts = [[0., -0., -.5], [1., 0., -.5]]
    expected = editor.reference_digest(cache, pts, 'world')
    pts[0][1] = 0
    assert editor.reference_digest(cache, pts, 'world') == expected
    assert editor.reference_digest(cache, pts, 'map') != expected
    assert editor.reference_digest(cache, pts[::-1], 'world') != expected
    changed = np.array(pts)
    changed[1, 2] += 1e-9
    assert editor.reference_digest(cache, changed, 'world') != expected
    changed[1, 2] = np.nan
    with pytest.raises(ValueError):
        editor.reference_digest(cache, changed, 'world')
    cache.desktop.digest = 'b'*64
    assert editor.reference_digest(cache, pts, 'world') != expected
    cache.desktop.digest = 'a'*64
    cache.envelope = editor.DESKTOP
    assert editor.reference_digest(cache, pts, 'world') != expected


@pytest.mark.parametrize("angle,width", [(0, 1.5), (27, 1.8), (81, 2.6), (154, 3.2)])
def test_centerline_cross_sections_follow_heading(tmp_path, angle, width):
    xyz, *_ = scene("long", width, 0.)
    a = np.radians(angle)
    turn = np.array([[np.cos(a), np.sin(a), 0.], [-np.sin(a), np.cos(a), 0.], [0., 0., 1.]])
    shift = np.array([-6., 4., 2.])
    cloud = (xyz @ turn + shift).astype('f')
    cache = editor.PlanningCache(cloud)
    planner = pct_global.DesktopPlanner(cache, tmp_path/"unused", "")
    x = np.linspace(0., 12., 51)
    path = np.c_[x, x*0.+width/4, x*0.-.5] @ turn + shift
    for seed in (path, path[::-1]):
        result = np.array(planner.center(seed, [25], [], editor.execution_route_error))
        np.testing.assert_array_equal(result[[0,-1]], seed[[0,-1]])
        np.testing.assert_array_equal(result[:,2], seed[:,2])
        assert not editor.execution_route_error(cache, result)
        assert not cache.pct().supported(result)
        lateral = ((result-shift) @ turn.T)[:,1]
        assert abs(lateral[25]) < width/6
        assert np.linalg.norm(result[25]-seed[25]) <= .600001
        assert np.degrees(pct_global._turns(result).max()) < 3.
        locked = planner.center(seed, [25], [25], editor.execution_route_error)
        np.testing.assert_array_equal(locked[25], seed[25])


def test_no_invented_wall_and_no_jump_over_gaps(tmp_path):
    xyz, *_ = scene("long", 2., 0.)
    x = np.linspace(0., 12., 51)
    path = np.c_[x, x*0.+.42, x*0.-.50]
    open_side = xyz[xyz[:,1] < .98]
    cache = editor.PlanningCache(open_side)
    planner = pct_global.DesktopPlanner(cache, tmp_path/"unused", "")
    np.testing.assert_array_equal(planner.center(path, [25], [], editor.execution_route_error), path)
    # Under the centre of the corridor the floor is absent. An upper
    # storey with identical XY must never be used to fill the void.
    hole = (np.abs(xyz[:,0]-6.) < .45) & (np.abs(xyz[:,1]) < .24)
    cloud = np.vstack((xyz[~hole], xyz+[0., 0., 3.])).astype("f")
    planner.cache = editor.PlanningCache(cloud)
    result = np.asarray(planner.center(path, [25], [], editor.execution_route_error))
    # PCT support is measured at grid centres, up to half a cell
    # from the continuous path. Check the actual traversed grid row.
    assert np.rint(result[25, 1]/editor.RES)*editor.RES >= .24
    assert planner._supported_surface(result, planner.cache.pct().cells[
        planner.cache.pct()._endpoint(path[0].tolist(), 1), 4]) is not None
    assert not planner.cache.pct().supported(result)
    np.testing.assert_array_equal(path[:,2], result[:,2])


def test_band_solve_pins_and_uneven_spacing():
    from tools.pct_preprocess import centerline
    rng = np.random.default_rng(72)
    ds = rng.uniform(.10, .72, 31)
    mass = (np.r_[0., ds]+np.r_[ds, 0.])*.5
    diag, b, c = centerline._smoothness(ds, mass, np.zeros(len(mass)))
    diag += mass
    rhs, v = rng.normal(size=(2, len(mass), 2))
    pins = np.zeros(len(mass), dtype=bool)
    pins[[0, 7, 8, 20, -1]] = True
    expected = v.copy()
    full = np.diag(diag)+np.diag(b,1)+np.diag(b,-1)+np.diag(c,2)+np.diag(c,-2)
    expected[~pins] = np.linalg.solve(full[~pins][:,~pins], rhs[~pins]-full[~pins][:,pins]@v[pins])
    actual = centerline._band_solve(diag, b, c, rhs, pins, v)
    np.testing.assert_allclose(actual, expected, atol=1e-9)
