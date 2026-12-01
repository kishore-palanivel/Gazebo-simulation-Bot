#!/usr/bin/env python3
"""Exercise same-stamp SLAM updates through the production callback graph.

Corrections are synthetic; transport, RF2O and SLAM are replaced by the existing
raycast fixture. This does not establish live Gazebo mission success.
"""
import json
import math
from unittest.mock import patch

from callback_trials import CallbackTrial, ROOT, guard_module
from mecanum_bot_navigation.localization_health import PoseMonitor


class CorrectionTrial(CallbackTrial):
    def tf(self, parent, child, stamp):
        tf = super().tf(parent, child, stamp)
        if parent == 'map':
            # The broadcast stamp advances at 10 Hz; the correction is updated
            # between broadcasts, as can happen in an asynchronous mapper.
            tf.transform.translation.x = .02 * (int(math.floor(self.now*25+1e-6)) % 2)
        return tf


def main():
    results = {}
    for before in (True, False):
        trial = CorrectionTrial('airmouse_practice', 900., noise=.005)
        trial.output = ROOT/'reports/slam_correction'/('before' if before else 'after')
        trial.output.mkdir(parents=True, exist_ok=True)
        if before:
            with patch.object(guard_module, 'slam_correction_monitor',
                              lambda: PoseMonitor(max_speed=.5, max_yaw_rate=1., slack=.3)):
                result = trial.run()
            assert result['guard_latched'] and result['guard_stop_reason'] == 'slam_same_stamp_changed'
        else:
            result = trial.run()
            assert result['success'] and result['collisions'] == 0
            assert result['truth_home_error_m'] < .12 and not result['guard_latched']
        results['before' if before else 'after'] = result
    (ROOT/'reports/slam_correction/comparison.json').write_text(json.dumps(results, indent=2)+'\n')


if __name__ == '__main__':
    main()
