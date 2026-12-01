from mecanum_bot_navigation.autonomous_mission import ReadinessGate


def test_transient_tf_loss_recovers_without_error():
    gate=ReadinessGate()
    assert gate.observe(True,0.,8.,0.)=='ready'
    assert gate.observe(False,0.4,8.,0.)=='waiting'
    assert gate.observe(False,2.,8.,0.)=='waiting'
    assert gate.observe(True,3.,8.,0.)=='ready'
    assert gate.failed_since is None


def test_persistent_tf_loss_expires():
    gate=ReadinessGate()
    assert gate.observe(False,10.,8.,0.)=='waiting'
    assert gate.observe(False,17.9,8.,0.)=='waiting'
    assert gate.observe(False,18.,8.,0.)=='expired'


def test_startup_requires_continuous_ready_period():
    gate=ReadinessGate()
    assert gate.observe(True,0.,8.,1.)=='waiting'
    assert gate.observe(True,0.5,8.,1.)=='waiting'
    assert gate.observe(False,0.6,8.,1.)=='waiting'
    assert gate.observe(True,0.7,8.,1.)=='waiting'
    assert gate.observe(True,1.8,8.,1.)=='ready'
