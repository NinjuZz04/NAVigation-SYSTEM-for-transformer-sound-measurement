#!/usr/bin/env python3

import argparse
from pathlib import Path
from urllib.parse import urlencode
import webbrowser


def find_dashboard():
    source_dashboard = Path(__file__).with_name('gui.html')
    if source_dashboard.is_file():
        return source_dashboard

    try:
        from ament_index_python.packages import get_package_share_directory
    except ImportError as exc:
        raise RuntimeError(
            'Could not find gui.html beside the launcher. Build and '
            'source the '
            'ROS workspace before using the installed launcher.'
        ) from exc

    installed_dashboard = (
        Path(get_package_share_directory('hitachi_navigation'))
        / 'web'
        / 'gui.html'
    )
    if not installed_dashboard.is_file():
        raise FileNotFoundError(
            f'Dashboard HTML not found: {installed_dashboard}'
        )
    return installed_dashboard


def main(args=None):
    parser = argparse.ArgumentParser(
        description='Open the Hitachi robot dashboard in your web browser.'
    )
    parser.add_argument(
        '--rosbridge',
        help=(
            'Rosbridge WebSocket URL '
            '(for example ws://192.168.1.20:9090).'
        ),
    )
    parser.add_argument(
        '--cmd-vel-topic',
        default='/cmd_vel',
        help=(
            'ROS 2 Twist topic used for manual drive '
            '(default: /cmd_vel).'
        ),
    )
    parser.add_argument(
        '--odom-topic',
        default='/odom',
        help=(
            'ROS 2 odometry topic displayed in the dashboard '
            '(default: /odom).'
        ),
    )
    options = parser.parse_args(args)

    for argument, topic in (
        ('--cmd-vel-topic', options.cmd_vel_topic),
        ('--odom-topic', options.odom_topic),
    ):
        if (
            not topic.startswith('/')
            or topic.endswith('/')
            or '//' in topic
            or any(character.isspace() for character in topic)
        ):
            parser.error(f'{argument} must be an absolute ROS topic name.')

    dashboard_url = find_dashboard().resolve().as_uri()
    query = {
        'cmd_vel': options.cmd_vel_topic,
        'odom': options.odom_topic,
    }
    if options.rosbridge:
        query['rosbridge'] = options.rosbridge
    dashboard_url = f'{dashboard_url}?{urlencode(query)}'

    if not webbrowser.open(dashboard_url, new=2):
        raise RuntimeError('Could not open a browser for the robot dashboard.')

    print(f'Opened robot dashboard: {dashboard_url}')


if __name__ == '__main__':
    main()
