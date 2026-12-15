import time
from types import SimpleNamespace

from hitachi_navigation.line_follower_test import LineFollowerCornerOut
from std_srvs.srv import SetBool


class FakeLogger:
    def info(self, message):
        pass


def make_follower():
    published_states = []
    stopped = []
    follower = SimpleNamespace(
        following_enabled=False,
        line_detector_data_received=True,
        last_detection_time=time.monotonic(),
        detector_timeout=0.6,
        last_control_time=0.0,
        stop_robot=lambda: stopped.append(True),
        get_logger=lambda: FakeLogger(),
        published_states=published_states,
        stopped=stopped,
    )
    follower.publish_following_state = lambda: published_states.append(
        follower.following_enabled
    )
    return follower


def call_service(follower, enabled):
    request = SetBool.Request()
    request.data = enabled
    response = SetBool.Response()
    LineFollowerCornerOut.set_following_enabled(follower, request, response)
    return response


def test_enable_rejects_stale_detector_data():
    follower = make_follower()
    follower.line_detector_data_received = False

    response = call_service(follower, True)

    assert not response.success
    assert 'stale' in response.message
    assert not follower.following_enabled
    assert not follower.published_states


def test_enable_accepts_fresh_data_when_line_is_not_visible():
    follower = make_follower()

    response = call_service(follower, True)

    assert response.success
    assert follower.following_enabled
    assert follower.published_states == [True]


def test_disable_stops_and_publishes_disabled_state():
    follower = make_follower()
    follower.following_enabled = True

    response = call_service(follower, False)

    assert response.success
    assert not follower.following_enabled
    assert follower.stopped == [True]
    assert follower.published_states == [False]
