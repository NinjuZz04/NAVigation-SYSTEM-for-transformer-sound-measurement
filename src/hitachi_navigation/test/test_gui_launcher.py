from urllib.parse import parse_qs, urlparse

from hitachi_navigation import gui_launcher


def test_main_uses_standard_robot_topics(monkeypatch):
    opened = []
    monkeypatch.setattr(
        gui_launcher.webbrowser,
        'open',
        lambda url, new=0: opened.append(url) or True
    )

    gui_launcher.main([])

    query = parse_qs(urlparse(opened[0]).query)
    assert query['cmd_vel'] == ['/cmd_vel']
    assert query['odom'] == ['/odom']


def test_main_accepts_topic_overrides(monkeypatch):
    opened = []
    monkeypatch.setattr(
        gui_launcher.webbrowser,
        'open',
        lambda url, new=0: opened.append(url) or True
    )

    gui_launcher.main([
        '--cmd-vel-topic', '/robot/cmd_vel',
        '--odom-topic', '/robot/odom',
    ])

    query = parse_qs(urlparse(opened[0]).query)
    assert query['cmd_vel'] == ['/robot/cmd_vel']
    assert query['odom'] == ['/robot/odom']
