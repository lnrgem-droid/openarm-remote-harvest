"""Startup hold must be released once, and only a positive service reply counts."""
from pathlib import Path
import sys
from types import SimpleNamespace
from unittest.mock import Mock, patch

import pytest

pytest.importorskip("rclpy")
sys.path.insert(0, str(Path(__file__).parents[1] / "scripts"))
import release_startup_hold as hold


@pytest.mark.parametrize("ready,done,accepted", [
    (False, False, False), (True, False, False), (True, True, False), (True, True, True),
])
def test_release_requires_discovery_and_positive_reply(ready, done, accepted):
    node = Mock()
    client = node.create_client.return_value
    client.wait_for_service.return_value = ready
    future = client.call_async.return_value
    future.done.return_value = done
    future.result.return_value = SimpleNamespace(success=accepted, message="test response")
    with patch.object(hold.rclpy, "spin_until_future_complete") as spin:
        if accepted:
            hold.release(node, "leader")
        else:
            with pytest.raises(RuntimeError):
                hold.release(node, "leader")
    node.create_client.assert_called_once_with(hold.SetBool, "/leader/openarm_gravity_pd/startup_hold")
    if ready:
        client.call_async.assert_called_once()
        assert client.call_async.call_args.args[0].data is False
        spin.assert_called_once_with(node, future, timeout_sec=8.0)
    else:
        client.call_async.assert_not_called()
        spin.assert_not_called()
