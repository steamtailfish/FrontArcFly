"""Check the PX4 v1.16 onboard log after its logger has flushed."""
import json
from pathlib import Path

import numpy as np
from pyulog import ULog

from verify import require, table


def verify_ulog(path, events):
    topics = ['vehicle_status', 'vehicle_command', 'vehicle_land_detected', 'estimator_status_flags']
    log = ULog(str(path), message_name_filter_list=topics)
    require(not log.dropouts, 'PX4 reported missing data in ULog')
    status, command, landing, flags = [log.get_dataset(topic).data for topic in topics]
    for key, value in [('EKF2_EV_CTRL', 15), ('EKF2_GPS_CTRL', 0), ('SYS_HAS_GPS', 0),
                       ('EKF2_HGT_REF', 3), ('EKF2_EV_DELAY', 0)]:
        require(log.initial_parameters.get(key) == value, f'Unexpected SITL parameter {key}')

    # MAV_CMD_COMPONENT_ARM_DISARM. The second parameter must not request force.
    requests = (command['command'] == 400) & (command['from_external'] == 1)
    require(command['param1'][requests].tolist() == [1., 0.] and (command['param2'][requests] == 0).all(),
            'Expected one normal external arm and one normal external disarm')
    arm, disarm = command['timestamp'][requests] * 1e-6
    armed = status['arming_state'] == 2
    changes = np.flatnonzero(np.diff(armed)) + 1
    require(not armed[0] and not armed[-1] and len(changes) == 2, 'Unexpected PX4 arming sequence')
    armed_at, disarmed_at = status['timestamp'][changes] * 1e-6
    require((status['nav_state'][armed] == 14).all() and not status['failsafe'][armed].any(),
            'PX4 left Offboard or triggered failsafe while armed')

    # A ROS heartbeat confirming disarm can arrive later than the disarm itself.
    # Compare the command and PX4 state with the Gazebo contacts in simulator time.
    floor = [float(r['sim']) for r in table('contacts.csv')
             if r['surface'] == 'ground' and float(r['time']) > events['land']]
    touchdown = min(floor)
    in_air = landing['timestamp'][landing['landed'] == 0] * 1e-6
    require(len(in_air) and armed_at <= in_air[0] < touchdown, 'Missing airborne detection')
    ground = landing['timestamp'][landing['landed'] == 1] * 1e-6
    landed = ground[ground > in_air[-1]]
    require(len(landed) and arm <= armed_at < touchdown <= landed[0] < disarm <= disarmed_at,
            'Ground contact, PX4 landing and normal disarm out of order')

    timestamps = flags['timestamp'] * 1e-6
    window = (timestamps >= armed_at) & (timestamps <= disarmed_at)
    samples = timestamps[window]
    require(len(samples) > 10 and np.diff(np.r_[armed_at, samples, disarmed_at]).max() < 1.5,
            'Missing estimator samples')
    for key in ('cs_ev_pos', 'cs_ev_hgt', 'cs_ev_vel', 'cs_ev_yaw',
                'cs_gnss_pos', 'cs_gnss_vel', 'cs_gps_hgt', 'cs_gnss_yaw'):
        require((flags[key][window] == key.startswith('cs_ev')).all(), 'Estimator changed: ' + key)

    return dict(px4_external_vision=True, px4_gnss_fusion=False, px4_armed_offboard_only=True,
                px4_normal_arm_disarm=True, touchdown_sim_s=touchdown,
                px4_landed_sim_s=landed[0], px4_disarm_request_sim_s=disarm,
                px4_disarmed_sim_s=disarmed_at)


if __name__ == '__main__':
    flight_log, = Path('ulog').rglob('*.ulg')
    metrics = json.loads(Path('trajectory.json').read_text())
    metrics.update(verify_ulog(flight_log, json.loads(Path('events.json').read_text())))
    report = json.dumps(metrics, indent=2, allow_nan=False)
    Path('metrics.json').write_text(report + '\n')
    print('PASS', report)
