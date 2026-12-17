from disaster_city.course_overlay import navigation_target, route_dots, COUNT


def test_show_actual_remaining_path_only():
    path = [(0, i/20) for i in range(21)] + [(i/20, 1) for i in range(1,21)]
    dots = route_dots((0,.5), (1,1), path)
    assert 0 < len(dots) <= COUNT
    assert all((x == 0 and y > .5) or y == 1 for x,y in dots)
    assert not route_dots((0,.5), (1,0), path)
    assert not route_dots((0,.5), (1,1), [])
    assert not route_dots((4,.5), (1,1), path)
    assert not route_dots((0,.5), None, path)


def test_yield_and_arrival_markers():
    r = dict(id=2, version=5, nav_status='navigating', target=[2, 4])
    passing = dict(robot=2, version=5, point=[1, 3])
    assert navigation_target(r, passing) == [1, 3]
    assert navigation_target(r, dict(passing, robot=1)) == [2, 4]
    assert navigation_target(r, dict(passing, version=4)) == [2, 4]
    assert navigation_target(r, None) == [2, 4]
    for status in ('work_area','arrived','aside','idle'):
        assert navigation_target(dict(r, nav_status=status), passing) is None
