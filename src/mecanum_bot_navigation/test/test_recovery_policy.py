from mecanum_bot_navigation.recovery_policy import RecoveryPolicy


def test_successful_recentering_does_not_consume_failure_budget():
    policy=RecoveryPolicy(8)
    for i in range(20):
        policy.enter()
        assert not policy.clear(True,i*2.)
        assert policy.clear(True,i*2.+.6)
    assert policy.total_entries==20 and policy.consecutive_failures==0


def test_map_boundary_chatter_requires_continuous_settle_time():
    policy=RecoveryPolicy(8);policy.enter()
    assert not policy.clear(True,0.)
    assert not policy.clear(False,.2)
    assert not policy.clear(True,.3)
    assert not policy.clear(True,.6)
    assert policy.clear(True,.9)


def test_persistent_failed_recovery_still_has_bounded_limit():
    policy=RecoveryPolicy(3)
    assert not policy.failure()
    assert not policy.failure()
    assert policy.failure()
    policy.normal_progress(10.,True)
    policy.normal_progress(14.,True)
    assert policy.consecutive_failures==0
