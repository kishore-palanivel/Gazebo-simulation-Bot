from types import SimpleNamespace as NS
from mecanum_bot_navigation import autonomous_mission as module


def test_sigint_publish_race_still_saves_and_destroys_node(monkeypatch):
    calls=[]
    def stop():raise module._rclpy.RCLError('publisher context invalid during SIGINT')
    node=NS(stop=stop,save=lambda:calls.append('save'),destroy_node=lambda:calls.append('destroy'))
    monkeypatch.setattr(module,'Mission',lambda:node)
    monkeypatch.setattr(module.rclpy,'init',lambda **kwargs:None)
    def spin(node):raise KeyboardInterrupt
    monkeypatch.setattr(module.rclpy,'spin',spin)
    monkeypatch.setattr(module.rclpy,'ok',lambda:False)
    module.main()
    assert calls==['save','destroy']
