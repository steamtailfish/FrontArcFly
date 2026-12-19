"""Score the actual Gazebo flight independently of the planner and its input topics."""
from pathlib import Path
import csv
import json

import numpy as np

from scene import ENVELOPE, MOUNT, PILLAR, SCENE, SIZE


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


def table(path):
    with open(path, newline='') as f:
        return list(csv.DictReader(f))


def positions(path):
    values = np.array([[float(row[k]) for k in ('time', 'x', 'y', 'z')] for row in table(path)])
    require(len(values) > 100 and np.isfinite(values).all(), 'Missing samples: ' + path)
    return values[:, 0], values[:, 1:]


def verify(events, goals, markers, clouds, trajectories, flying_clouds, centre_margin):
    def interval(t, start, end):
        return (t >= events[start]) & (t < events[end])

    def median(t, xyz, start, end):
        data = xyz[interval(t, start, end)]
        require(len(data) > 3, 'Missing positions at ' + start)
        return np.median(data, axis=0)

    blocked = SCENE == 'blocked'
    require(len(goals) == 1 and clouds > 18 and flying_clouds >= 8,
            'Expected one RViz goal and D455 point clouds')
    clicked = np.array([goals[0].x, goals[0].y])
    t, truth = positions('truth.csv')
    tm, odom = positions('odometry.csv')
    ground = median(t, truth, 'ready', 'takeoff')
    hover = median(t, truth, 'hover', 'click')
    origin = median(tm, odom, 'ready', 'takeoff')
    require(abs(hover[2] - ground[2] - 1) < 0.10, 'Takeoff height failed')
    requested = ground[:2] + clicked - origin[:2]
    require(np.linalg.norm(requested - hover[:2] - [2.75, 0]) < 0.10, 'Unexpected RViz click')
    if blocked:
        require('blocked' in events and not trajectories, 'Expected HOLD without an executable path')
        target = hover
        held = 'blocked'
    else:
        require(len(markers) > 1 and trajectories > 1, 'Missing goal markers or trajectory')
        goal = np.array([markers[0].x, markers[0].y, markers[0].z])
        require(np.linalg.norm(clicked - goal[:2]) < 1e-4, 'RViz goal differs from accepted goal')
        require(abs(goal[2] - origin[2] - 1) < 0.06, 'Goal is not 1 m above the launch plane')
        target = ground + goal - origin
        held = 'arrived'
    flight = interval(t, 'takeoff', 'disarmed')
    path = truth[flight]
    require(np.diff(t[flight]).max() < 0.15, 'Gap in Gazebo pose evidence')
    tracking = interval(t, 'click' if blocked else 'track', 'settled' if blocked else 'arrived')
    require(tracking.any(), 'Missing tracking or blocked hover evidence')
    height_error = np.abs(truth[tracking, 2] - target[2]).max()
    require(height_error < 0.15, 'Excessive vertical excursion during the planar flight')
    spacing = np.linalg.norm(np.diff(path[:, :2], axis=0), axis=1).max()
    obstacle = {}
    surface = 6.45  # front wall
    if PILLAR is not None:
        # Reject any "avoidance" run where flying straight would also work.
        centre = np.array(PILLAR[:2])
        half = np.array(SIZE[:2]) / 2
        line = np.linspace(hover[:2], requested, 500)
        require((np.abs(line - centre) < half).all(axis=1).any(), 'Unobstructed click')
        distances = np.linalg.norm(np.maximum(np.abs(path[:, :2] - centre) - half, 0), axis=1)
        clearance = distances.min() - ENVELOPE - spacing / 2
        require(clearance > 0, f'X500 envelope overlaps obstacle: {clearance:.3f} m')
        require(clearance + ENVELOPE >= centre_margin,
                f'Missed configured centre-to-surface margin of {centre_margin:.3f} m')
        surface = centre[0] - half[0]
        obstacle = dict(obstacle_centre_m=PILLAR, obstacle_size_m=SIZE,
                        required_centre_to_surface_m=centre_margin,
                        min_centre_to_surface_m=distances.min(), clearance_m=clearance)
    contacts = table('contacts.csv')
    require(not any(r['surface'] == 'obstacle' for r in contacts), 'Obstacle contact recorded')
    floor = np.array([float(r['time']) for r in contacts if r['surface'] == 'ground'])
    require((floor < events['takeoff']).any() and (floor > events['land']).any()
            and not interval(floor, 'hover', 'land').any(), 'Unexpected or missing floor contact')
    touchdown = floor[floor > events['land']].min()
    require(touchdown < events['disarm_feedback'], 'Disarmed before touchdown')
    settled = truth[interval(t, held, 'land') & (t > events['land'] - 1.)]
    require(len(settled) > 10, 'Missing settled hover')
    final = np.median(settled, axis=0)
    error = np.linalg.norm(final - target)
    require(error <= 0.30, f'Outside hover tolerance: {error:.3f} m')
    if blocked:
        displacement = np.linalg.norm(truth[interval(t, 'click', 'land'), :2] - hover[:2], axis=1)
        require(displacement.max() <= 0.10, 'Vehicle moved toward blocked goal')
        outcome = dict(blocked_hold=True, max_hover_drift_m=displacement.max())
    else:
        outcome = dict(goal_enu_m=goal.tolist(), target_error_m=error,
                       click_to_arrival_s=events['arrived']-events['click'])
    require(abs(truth[-1, 2] - ground[2]) < 0.04, 'Gazebo vehicle not on ground')
    touchdown_error = np.linalg.norm(truth[-1, :2] - target[:2])
    require(touchdown_error <= 0.30, f'Landing displaced from goal: {touchdown_error:.3f} m')
    times = np.array([[float(row[k]) for k in ('time', 'sim', 'centre_mm')] for row in table('frames.csv')])
    frames = times[interval(times[:, 0], 'hover', 'land')]
    require(len(frames) > 30, 'Missing depth frames')
    distance = np.median(frames[frames[:, 0] < events['click'], 2]) / 1000
    require(abs(distance - (surface - MOUNT[0] - hover[0])) < 0.10,
            'Initial D455 depth inconsistent with the scene')
    metrics = dict(scene=SCENE, clicked_xy_m=clicked.tolist(), hover_height_m=hover[2]-ground[2],
                   final_horizontal_error_m=touchdown_error,
                   envelope_radius_m=ENVELOPE, max_sample_spacing_m=spacing,
                   lateral_excursion_m=np.abs(path[:, 1]-ground[1]).max(),
                   obstacle_contacts=0, touchdown_to_disarm_feedback_s=events['disarm_feedback']-touchdown,
                   depth_hz=(len(frames)-1)/(frames[-1, 0]-frames[0, 0]),
                   initial_depth_m=distance, point_clouds=clouds, planned_paths=trajectories,
                   tracking_clouds=flying_clouds, max_tracking_height_error_m=height_error,
                   **outcome, **obstacle)
    Path('trajectory.json').write_text(json.dumps(metrics, indent=2, allow_nan=False) + '\n')
