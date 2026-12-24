from logging_setup import REPLAY_LOG_ENV_VAR, replay_log_path


def test_replay_log_path_unset():
    assert replay_log_path({}) is None


def test_replay_log_path_blank():
    assert replay_log_path({REPLAY_LOG_ENV_VAR: "   "}) is None


def test_replay_log_path_set():
    environ = {REPLAY_LOG_ENV_VAR: "  logs/example.hoot  "}
    assert replay_log_path(environ) == "logs/example.hoot"
