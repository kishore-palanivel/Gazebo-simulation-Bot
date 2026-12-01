from mecanum_bot_navigation.recovery_policy import ProgressWatchdog


def test_new_goal_after_deliberate_wait_gets_a_real_progress_window():
    watchdog=ProgressWatchdog(12.)
    assert not watchdog.blocked(100.,0.,False,True)
    assert not watchdog.blocked(120.,0.,True)
    assert not watchdog.blocked(120.05,0.,True)
    assert watchdog.blocked(132.01,0.,True)


def test_replanning_and_recovery_do_not_restart_continuous_demand():
    watchdog=ProgressWatchdog(12.)
    assert not watchdog.blocked(10.,9.,True)
    for now in [11.,15.,20.,22.]:assert not watchdog.blocked(now,9.,True)
    assert watchdog.blocked(22.01,9.,True)


def test_measured_progress_resets_timeout_without_resetting_demand():
    watchdog=ProgressWatchdog(12.)
    assert not watchdog.blocked(10.,9.,True)
    assert not watchdog.blocked(22.,21.,True)
    assert watchdog.blocked(33.1,21.,True)


def test_uncommanded_observation_wait_does_not_count_as_stuck():
    watchdog=ProgressWatchdog(12.)
    assert not watchdog.blocked(10.,9.,True)
    assert not watchdog.blocked(15.,9.,False)
    assert not watchdog.blocked(40.,9.,True)
    assert watchdog.blocked(52.1,9.,True)
